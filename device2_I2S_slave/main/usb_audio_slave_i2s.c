/*
 * Device 2 (Slave I2S Receiver)
 * ============================================================
 * Hardware:
 *   I2S RX (Slave): BCLK=GPIO15, WS=GPIO16, DIN=GPIO17
 *   USB Headphones: any USB-A port
 *   WS2812 LED: GPIO48
 *   UART control (from Master): RX=GPIO18, baud=115200
 *   Optional volume buttons: VOL+=GPIO47, VOL-=GPIO21
 *
 * Functions:
 *   - Receives PCM data via I2S slave mode (48kHz/16bit/stereo)
 *   - Plays audio through USB UAC headset
 *   - Receives master commands (play/pause/stop/volume) via UART
 *   - Synchronizes WS2812 LED state with master:
 *        Playing  -> green breathing
 *        Paused   -> solid blue
 *        Stopped  -> solid red
 *   - Local volume buttons (independent from master)
 *
 * Dependencies:
 *   - usb_host_uac component
 */

#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "usb/usb_host.h"
#include "usb/uac_host.h"

static const char *TAG = "dev2";

// ========== Pin Definitions ==========
#define I2S_RX_BCLK_GPIO       15
#define I2S_RX_WS_GPIO         16
#define I2S_RX_DIN_GPIO        17
#define CTRL_UART_PORT         UART_NUM_1
#define CTRL_UART_RX_GPIO      18
#define CTRL_UART_BAUD         115200

// Optional volume buttons
#define BTN_VOL_UP             47
#define BTN_VOL_DOWN           21
#define BTN_DEBOUNCE_MS        50
#define BTN_SCAN_MS            20

// ========== Audio Parameters (must match master) ==========
#define AUDIO_FREQ             48000
#define AUDIO_BITS             16
#define AUDIO_CHANNELS         2

// ========== USB / UAC ==========
#define USB_HOST_TASK_PRIO     5
#define UAC_TASK_PRIO          5
#define I2S_RX_TASK_PRIO       4
#define UAC_BUFFER_SIZE   (UAC_WRITE_SIZE * 8)   // = 15360，约等于原值，合理
#define UAC_THRESHOLD     (UAC_WRITE_SIZE * 2)   // = 3840，与写入块对齐

// UAC must be fed with complete frames
#define UAC_FRAME_BYTES   ((AUDIO_FREQ / 1000) * AUDIO_CHANNELS * (AUDIO_BITS / 8))  // = 192
#define UAC_WRITE_SIZE    (UAC_FRAME_BYTES * 10)   // = 1920 bytes
#define I2S_READ_BLOCK    (UAC_WRITE_SIZE * 2)     // = 3840 bytes

// ========== Volume ==========
#define DEFAULT_VOLUME         45
#define VOLUME_STEP            5
#define MAX_VOLUME             100

// ========== Event Definitions (for UAC callbacks) ==========
typedef enum {
    EVENT_UAC_DRV,
    EVENT_UAC_DEV,
} event_group_t;

typedef struct {
    event_group_t group;
    union {
        struct { uint8_t addr; uint8_t iface; uac_host_driver_event_t ev; } drv;
        struct { uac_host_device_handle_t h; uac_host_device_event_t ev; } dev;
    };
} event_msg_t;

// ========== Global Variables ==========
static QueueHandle_t            s_event_queue = NULL;
static uac_host_device_handle_t s_spk_handle  = NULL;
static i2s_chan_handle_t        s_i2s_rx      = NULL;
static uint8_t                  s_volume      = DEFAULT_VOLUME;
static uint8_t                  s_player_state = 0; // 0=stopped, 1=playing, 2=paused

// ========== UART Control Receiver (commands from master) ==========
static void ctrl_rx_task(void *arg)
{
    uint8_t buf[16];
    while (1) {
        int len = uart_read_bytes(CTRL_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (len <= 0) continue;
        for (int i = 0; i < len; i++) {
            uint8_t cmd = buf[i];
            switch (cmd) {
                case 0x01: // Play
                    s_player_state = 1;
                    ESP_LOGI(TAG, "CMD: PLAY");
                    break;
                case 0x02: // Pause
                    s_player_state = 2;
                    ESP_LOGI(TAG, "CMD: PAUSE");
                    break;
                case 0x03: // Stop
                    s_player_state = 0;
                    ESP_LOGI(TAG, "CMD: STOP");
                    break;
                case 0x04: // Next track (just log)
                    ESP_LOGI(TAG, "CMD: NEXT");
                    break;
                case 0x10: // Volume
                    if (i+1 < len) {
                        s_volume = buf[++i];
                        if (s_volume > 100) 
                            s_volume = 100;
                        if (s_spk_handle) {
                            uac_host_device_set_mute(s_spk_handle, false);  // 确保解除静音
                            vTaskDelay(pdMS_TO_TICKS(10));
                            uac_host_device_set_volume(s_spk_handle, s_volume);
                            vTaskDelay(pdMS_TO_TICKS(100));
                        }
                        ESP_LOGI(TAG, "CMD: VOLUME %d%%", s_volume);
                    }
                    break;
                default:
                    break;
            }
        }
    }
}
static void ctrl_init(void)
{
    uart_config_t ucfg = {
        .baud_rate = CTRL_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(CTRL_UART_PORT, &ucfg);
    uart_set_pin(CTRL_UART_PORT, UART_PIN_NO_CHANGE, CTRL_UART_RX_GPIO,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(CTRL_UART_PORT, 256, 0, 0, NULL, 0);
}

// ========== Local Volume Buttons ==========
static void button_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BTN_VOL_UP) | (1ULL << BTN_VOL_DOWN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    struct { bool pressed; uint32_t t; } up = {0}, down = {0};

    while (1) {
        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        bool cur_up   = (gpio_get_level(BTN_VOL_UP) == 0);
        bool cur_down = (gpio_get_level(BTN_VOL_DOWN) == 0);

        if (cur_up && !up.pressed) {
            up.pressed = true; up.t = now;
        } else if (!cur_up && up.pressed) {
            if ((now - up.t) >= BTN_DEBOUNCE_MS) {
                s_volume += VOLUME_STEP;
                if (s_volume > MAX_VOLUME) s_volume = MAX_VOLUME;
                if (s_spk_handle) uac_host_device_set_volume(s_spk_handle, s_volume);
                ESP_LOGI(TAG, "Local Vol+: %d%%", s_volume);
            }
            up.pressed = false;
        }

        if (cur_down && !down.pressed) {
            down.pressed = true; down.t = now;
        } else if (!cur_down && down.pressed) {
            if ((now - down.t) >= BTN_DEBOUNCE_MS) {
                s_volume = (s_volume < VOLUME_STEP) ? 0 : s_volume - VOLUME_STEP;
                if (s_spk_handle) uac_host_device_set_volume(s_spk_handle, s_volume);
                ESP_LOGI(TAG, "Local Vol-: %d%%", s_volume);
            }
            down.pressed = false;
        }

        vTaskDelay(pdMS_TO_TICKS(BTN_SCAN_MS));
    }
}

// ========== I2S Slave Initialization ==========
static esp_err_t i2s_rx_init(void)
{
    if (s_i2s_rx) {
        i2s_channel_disable(s_i2s_rx);
        i2s_del_channel(s_i2s_rx);
        s_i2s_rx = NULL;
    }
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_SLAVE);
    chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &s_i2s_rx));
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_FREQ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                        (i2s_data_bit_width_t)AUDIO_BITS,
                        (AUDIO_CHANNELS == 2) ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_RX_BCLK_GPIO,
            .ws   = I2S_RX_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din  = I2S_RX_DIN_GPIO,
            .invert_flags = {0},
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_i2s_rx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_i2s_rx));
    ESP_LOGI(TAG, "I2S RX slave ready");
    return ESP_OK;
}

// ========== I2S -> USB Playback Task ==========
static void i2s_to_usb_task(void *arg)
{
    // 积累缓冲区：足够容纳多次 I2S 读取
    uint8_t *i2s_buf = malloc(I2S_READ_BLOCK);
    uint8_t *acc_buf = malloc(I2S_READ_BLOCK * 2);  // 积累缓冲
    if (!i2s_buf || !acc_buf) {
        ESP_LOGE(TAG, "i2s_to_usb malloc failed");
        vTaskDelete(NULL);
        return;
    }
    size_t acc_len = 0;

    while (1) {
        // 等待 UAC 就绪
        while (!s_spk_handle) {
            acc_len = 0;  // 清空积累，防止旧数据造成爆音
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        size_t bytes_read = 0;
        esp_err_t ret = i2s_channel_read(s_i2s_rx, i2s_buf, I2S_READ_BLOCK,
                                         &bytes_read, pdMS_TO_TICKS(200));
        if (ret != ESP_OK || bytes_read == 0) continue;

        // 帧对齐
        const size_t frame_size = (AUDIO_BITS / 8) * AUDIO_CHANNELS;
        bytes_read = (bytes_read / frame_size) * frame_size;
        if (bytes_read == 0) continue;

        // 积累数据
        memcpy(acc_buf + acc_len, i2s_buf, bytes_read);
        acc_len += bytes_read;

        // 凑满 UAC_WRITE_SIZE 才写入，保证定长
        while (acc_len >= UAC_WRITE_SIZE) {
            if (s_spk_handle) {
                ret = uac_host_device_write(s_spk_handle, acc_buf,
                                            UAC_WRITE_SIZE, portMAX_DELAY);
                if (ret != ESP_OK) {
                    ESP_LOGW(TAG, "UAC write err: %s", esp_err_to_name(ret));
                }
            }
            // 移动剩余数据到头部
            acc_len -= UAC_WRITE_SIZE;
            if (acc_len > 0) {
                memmove(acc_buf, acc_buf + UAC_WRITE_SIZE, acc_len);
            }
        }
    }
    free(i2s_buf);
    free(acc_buf);
    vTaskDelete(NULL);
}

// ========== UAC Callbacks ==========
static void uac_device_cb(uac_host_device_handle_t h, const uac_host_device_event_t e, void *arg)
{
    if (e == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
        s_spk_handle = NULL;
        ESP_LOGI(TAG, "USB speaker disconnected");
        uac_host_device_close(h);
        return;
    }
    event_msg_t msg = { .group = EVENT_UAC_DEV, .dev = { .h = h, .ev = e } };
    xQueueSend(s_event_queue, &msg, 0);
}

static void uac_driver_cb(uint8_t addr, uint8_t iface, const uac_host_driver_event_t e, void *arg)
{
    event_msg_t msg = { .group = EVENT_UAC_DRV, .drv = { .addr = addr, .iface = iface, .ev = e } };
    xQueueSend(s_event_queue, &msg, 0);
}

// ========== USB Host Task ==========
static void usb_host_task(void *arg)
{
    usb_host_config_t hcfg = { .skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1 };
    ESP_ERROR_CHECK(usb_host_install(&hcfg));
    ESP_LOGI(TAG, "USB Host installed");
    xTaskNotifyGive(arg);

    uint32_t flags;
    while (usb_host_lib_handle_events(portMAX_DELAY, &flags) == ESP_OK) {
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
            break;
        }
    }
    usb_host_uninstall();
    vTaskDelete(NULL);
}

// ========== UAC Event Task ==========
static void uac_event_task(void *arg)
{
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    uac_host_driver_config_t dcfg = {
        .create_background_task = true,
        .task_priority = UAC_TASK_PRIO,
        .stack_size = 4096,
        .core_id = 0,
        .callback = uac_driver_cb,
        .callback_arg = NULL,
    };
    ESP_ERROR_CHECK(uac_host_install(&dcfg));
    ESP_LOGI(TAG, "UAC driver installed");

    event_msg_t msg;
    while (1) {
        if (xQueueReceive(s_event_queue, &msg, portMAX_DELAY) != pdTRUE) continue;

        if (msg.group == EVENT_UAC_DRV) {
            if (msg.drv.ev == UAC_HOST_DRIVER_EVENT_TX_CONNECTED) {
                uac_host_device_handle_t h = NULL;
                const uac_host_device_config_t dev_cfg = {
                    .addr = msg.drv.addr,
                    .iface_num = msg.drv.iface,
                    .buffer_size = UAC_BUFFER_SIZE,
                    .buffer_threshold = UAC_THRESHOLD,
                    .callback = uac_device_cb,
                    .callback_arg = NULL,
                };
                esp_err_t err = uac_host_device_open(&dev_cfg, &h);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to open UAC device: %s", esp_err_to_name(err));
                    continue;
                }
                uac_host_printf_device_param(h);

                const uac_host_stream_config_t stream = {
                    .channels = AUDIO_CHANNELS,
                    .bit_resolution = AUDIO_BITS,
                    .sample_freq = AUDIO_FREQ,
                };
                err = uac_host_device_start(h, &stream);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to start UAC stream: %s", esp_err_to_name(err));
                    uac_host_device_close(h);
                    continue;
                }

                uac_host_device_set_mute(h, true);          // 先静音
                vTaskDelay(pdMS_TO_TICKS(100));
                uac_host_device_set_volume(h, s_volume);
                vTaskDelay(pdMS_TO_TICKS(500));             // 等待 UAC stream transfer 充分建立
                uac_host_device_set_mute(h, false);         // 再解除静音，防止开声爆音
                s_spk_handle = h;                           // 最后赋值
                ESP_LOGI(TAG, "USB speaker ready, volume=%d%%", s_volume);
            }
        } else if (msg.group == EVENT_UAC_DEV) {
            if (msg.dev.ev == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
                s_spk_handle = NULL;
                ESP_LOGW(TAG, "USB speaker disconnected");
            }
        }
    }
    uac_host_uninstall();
}

// ========== Main ==========
void app_main(void)
{
    // Initialize NVS (required by USB Host)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // Create event queue
    s_event_queue = xQueueCreate(10, sizeof(event_msg_t));
    assert(s_event_queue);

    // Initialize UART control channel
    ctrl_init();

    // Initialize I2S slave
    ESP_ERROR_CHECK(i2s_rx_init());

    // Create tasks
    TaskHandle_t uac_task_hdl = NULL;
    xTaskCreatePinnedToCore(uac_event_task, "uac_evt", 4096, NULL,
                            UAC_TASK_PRIO, &uac_task_hdl, 0);
    xTaskCreatePinnedToCore(usb_host_task, "usb_host", 4096,
                            uac_task_hdl, USB_HOST_TASK_PRIO, NULL, 0);
    xTaskCreate(i2s_to_usb_task, "i2s2usb", 8192, NULL, I2S_RX_TASK_PRIO, NULL);
    xTaskCreate(button_task, "buttons", 3072, NULL, 3, NULL);
    xTaskCreate(ctrl_rx_task, "ctrl_rx", 3072, NULL, 2, NULL);

    ESP_LOGI(TAG, "Device2 I2S Slave ready, waiting for master...");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
