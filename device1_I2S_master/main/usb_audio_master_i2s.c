/*
 * SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 *
 * Device 1 (Master)
 * ─────────────────────────────────────────────────────────────────
 * Hardware:
 *   SD card  SDMMC 1-bit   CLK=GPIO39  CMD=GPIO38  D0=GPIO40
 *   WS2812   LED           GPIO48
 *   Button    PLAY/PAUSE=GPIO0  VOL+=GPIO47  VOL-=GPIO21
 *   I2S TX   (→ Device2)   BCLK=GPIO15  WS=GPIO16  DOUT=GPIO17
 *
 * Functions:
 *   · Scan all MP3 files on the SD card, sort by filename, and play in a loop sequentially
 *   · Write decoded PCM data to both local USB headset and I2S TX simultaneously
 *   · Device2 receives PCM via I2S RX and outputs to its USB headset
 *   · LED status: Green blinking = Playing, Blue = Paused, Red = Stopped/Initializing
 *   · Three buttons: Single press PLAY/PAUSE = Play/Pause, VOL+/- = Volume
 *   · Auto-reset after 2 minutes of pause
 *   · Long press PLAY/PAUSE to skip to next track
 *
 * I2S Synchronization:
 *   Master provides BCLK + WS, Slave follows. PCM written to both USB and I2S in same call.
 */

#include <inttypes.h>
#include <string.h>
#include <dirent.h>
#include <sys/stat.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "sdmmc_cmd.h"
#include "led_strip.h"
#include "usb/usb_host.h"
#include "usb/uac_host.h"
#include "audio_player.h"

static const char *TAG = "dev1";

// ========== Pin Definitions ==========
#define SD_CLK_GPIO 39
#define SD_CMD_GPIO 38
#define SD_D0_GPIO 40
#define LED_GPIO 48
#define BTN_PLAY_PAUSE 0
#define BTN_VOL_UP 47
#define BTN_VOL_DOWN 21

#define I2S_TX_BCLK_GPIO 15
#define I2S_TX_WS_GPIO 16
#define I2S_TX_DOUT_GPIO 17

// UART control channel (Master -> Device2)
#define CTRL_UART_PORT UART_NUM_1
#define CTRL_UART_TX_GPIO 18
#define CTRL_UART_BAUD 115200

// ========== Task Priority ==========
#define USB_HOST_TASK_PRI 5
#define UAC_TASK_PRI 5
#define USER_TASK_PRI 2

// ========== SD Card / Playlist ==========
#define SD_MOUNT_POINT "/sdcard"
#define MAX_MP3_FILES 200
#define MAX_PATH_LEN 272

// ========== Audio Parameters ==========
#define DEFAULT_VOLUME 70
#define DEFAULT_FREQ 48000
#define DEFAULT_BITS 16
#define DEFAULT_CH 2
#define VOLUME_STEP 5
#define MAX_VOLUME 100

// ========== Buttons ==========
#define BTN_DEBOUNCE_MS 50
#define BTN_LONG_MS 1000
#define BTN_SCAN_MS 20

// ========== Auto Reset ==========
#define AUTO_RESET_MS (2 * 60 * 1000)

// ========== I2S TX Timeout ==========
#define I2S_TX_TIMEOUT_MS 50

// ========== LED Mode Select ==========
#define USE_EXTERNAL_LED   1
#define EXTERNAL_LED_GPIO  46

// ========== Playlist Structure ==========
typedef struct
{
    char paths[MAX_MP3_FILES][MAX_PATH_LEN];
    int count;
    int current;
} playlist_t;
static playlist_t s_pl = {0};

// ========== Event Type ==========
typedef enum
{
    EG_APP = 0,
    EG_UAC_DRV,
    EG_UAC_DEV,
} ev_group_t;

typedef enum
{
    AE_BTN_PLAY_PAUSE = 0,
    AE_BTN_VOL_UP,
    AE_BTN_VOL_DOWN,
    AE_AUTO_RESET,
    AE_NEXT_TRACK,
    AE_BTN_NEXT_TRACK,
} app_ev_t;

typedef struct
{
    ev_group_t grp;
    union
    {
        struct
        {
            app_ev_t type;
        } app;
        struct
        {
            uint8_t addr;
            uint8_t iface;
            uac_host_driver_event_t ev;
        } drv;
        struct
        {
            uac_host_device_handle_t h;
            uac_host_device_event_t ev;
        } dev;
    };
} q_msg_t;

// ========== Global Variables ==========
static QueueHandle_t s_q = NULL;
static TimerHandle_t s_reset_timer = NULL;
static uac_host_device_handle_t s_spk = NULL;
static i2s_chan_handle_t s_i2s_tx = NULL;
static TimerHandle_t s_idle_timer = NULL;

static uint32_t s_freq = DEFAULT_FREQ;
static uint8_t s_bits = DEFAULT_BITS;
static uint8_t s_ch = DEFAULT_CH;
static uint8_t s_vol = DEFAULT_VOLUME;
static bool s_playing = false;
static bool s_paused = false;
static bool s_stopping = false;             // true while pl_play_current() is in progress
static SemaphoreHandle_t s_idle_sem = NULL; // signaled by _player_cb when audio_task is truly idle
// static FILE    *s_fp      = NULL;
static sdmmc_card_t *s_card = NULL;

static void idle_timer_cb(TimerHandle_t t)
{
    xSemaphoreGive(s_idle_sem);
}

// ========== LED Functions ==========

#if USE_EXTERNAL_LED
// ── 外接 LED 模组（LEDC PWM 控制）──────────────────────
#include "driver/ledc.h"
#define LED_LEDC_CHANNEL  LEDC_CHANNEL_0
#define LED_LEDC_TIMER    LEDC_TIMER_0
#define LED_LEDC_FREQ_HZ  1000   // PWM 载波 1kHz，占空比控制亮灭

static esp_err_t led_init(void)
{
    ledc_timer_config_t tc = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_8_BIT,   // 0-255
        .timer_num        = LED_LEDC_TIMER,
        .freq_hz          = LED_LEDC_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tc);
    ledc_channel_config_t cc = {
        .gpio_num   = EXTERNAL_LED_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LED_LEDC_CHANNEL,
        .timer_sel  = LED_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&cc);
    return ESP_OK;
}
static void led_on(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL, 255);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL);
}
static void led_off(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL);
}

#else
{
    static led_strip_handle_t s_led = NULL;
    static esp_err_t led_init(void)
    {
        led_strip_config_t sc = {
            .strip_gpio_num = LED_GPIO,
            .max_leds = 1,
            .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
            .led_model = LED_MODEL_WS2812,
        };
        led_strip_rmt_config_t rc = {
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .resolution_hz = 10000000,
        };
        return led_strip_new_rmt_device(&sc, &rc, &s_led);
    }
    static void led_color(uint8_t r, uint8_t g, uint8_t b)
    {
        if (!s_led)
            return;
        led_strip_set_pixel(s_led, 0, r, g, b);
        led_strip_refresh(s_led);
    }
}

#endif

// ========== UART Control Transmission ==========
static void ctrl_init(void)
{
    uart_config_t ucfg = {
        .baud_rate = CTRL_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(CTRL_UART_PORT, &ucfg);
    uart_set_pin(CTRL_UART_PORT, CTRL_UART_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(CTRL_UART_PORT, 256, 0, 0, NULL, 0);
}
static void ctrl_send_byte(uint8_t b)
{
    uart_write_bytes(CTRL_UART_PORT, &b, 1);
}
static void ctrl_send_play(void)
{
    ctrl_send_byte(0x01);
}
static void ctrl_send_pause(void)
{
    ctrl_send_byte(0x02);
}
static void ctrl_send_stop(void)
{
    ctrl_send_byte(0x03);
}
static void ctrl_send_next(void)
{
    ctrl_send_byte(0x04);
}
static void ctrl_send_volume(uint8_t v)
{
    uint8_t buf[2] = {0x10, v};
    uart_write_bytes(CTRL_UART_PORT, (const char *)buf, 2);
}

// ========== I2S TX Initialization ==========
static esp_err_t i2s_tx_init(uint32_t rate, uint8_t bits, uint8_t ch)
{
    if (s_i2s_tx)
    {
        i2s_channel_disable(s_i2s_tx);
        i2s_del_channel(s_i2s_tx);
        s_i2s_tx = NULL;
    }
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_i2s_tx, NULL));
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG((i2s_data_bit_width_t)bits,
                                                        (ch == 2) ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_TX_BCLK_GPIO,
            .ws = I2S_TX_WS_GPIO,
            .dout = I2S_TX_DOUT_GPIO,
            .din = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_i2s_tx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_i2s_tx));
    return ESP_OK;
}

// ========== SD Card Initialization ==========
static esp_err_t sd_init(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = SD_CLK_GPIO;
    slot.cmd = SD_CMD_GPIO;
    slot.d0 = SD_D0_GPIO;
    slot.d1 = slot.d2 = slot.d3 = GPIO_NUM_NC;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mc = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };
    return esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mc, &s_card);
}

// ========== Playlist Scan ==========
static int cmp_path(const void *a, const void *b)
{
    return strcmp((const char *)a, (const char *)b);
}
static void pl_scan(void)
{
    memset(&s_pl, 0, sizeof(s_pl));
    DIR *dir = opendir(SD_MOUNT_POINT);
    if (!dir)
    {
        ESP_LOGE(TAG, "opendir failed");
        return;
    }
    struct dirent *e;
    while ((e = readdir(dir)) && s_pl.count < MAX_MP3_FILES)
    {
        if (e->d_type != DT_REG)
            continue;
        size_t n = strlen(e->d_name);
        if (n <= 4 || strcasecmp(e->d_name + n - 4, ".mp3") != 0)
            continue;
        snprintf(s_pl.paths[s_pl.count++], MAX_PATH_LEN, "%s/%s", SD_MOUNT_POINT, e->d_name);
    }
    closedir(dir);
    qsort(s_pl.paths, s_pl.count, MAX_PATH_LEN, cmp_path);
    ESP_LOGI(TAG, "Playlist: %d file(s)", s_pl.count);
    for (int i = 0; i < s_pl.count; i++)
        ESP_LOGI(TAG, "  [%d] %s", i, s_pl.paths[i]);
}

// Play the current track.
// MUST only be called from uac_task (the queue consumer), never from ISR/callback/other tasks.
// Uses s_stopping flag to suppress the IDLE callback that audio_player_stop() generates,
// preventing re-entrant calls to pl_next() which cause the stdio spinlock crash.
static void pl_play_current(void)
{
    if (s_pl.count == 0)
    {
        ESP_LOGE(TAG, "Empty playlist");
        return;
    }

    s_stopping = true;
    audio_player_stop();
    vTaskDelay(pdMS_TO_TICKS(50)); // 等 audio_task 处理 stop，避免新旧播放重叠
    s_stopping = false;

    const char *path = s_pl.paths[s_pl.current];
    FILE *fp = fopen(path, "rb"); // 局部变量，传给 audio_player 后不再管它
    if (!fp)
    {
        ESP_LOGE(TAG, "Cannot open: %s, skip", path);
        s_pl.current = (s_pl.current + 1) % s_pl.count;
        pl_play_current();
        return;
    }
    ESP_LOGI(TAG, "[%d/%d] %s", s_pl.current + 1, s_pl.count, path);
    audio_player_play(fp); // audio_player 负责 fclose(fp)，我们不再碰它
}

// static void pl_next(void)
// {
//     s_pl.current = (s_pl.current + 1) % s_pl.count;
//     ESP_LOGI(TAG, "→ Next [%d/%d]", s_pl.current + 1, s_pl.count);
//     pl_play_current();
//     ctrl_send_next();
// }
// 改成带参数版本，is_auto=true 表示歌曲自然播完触发，false 表示手动长按
static void pl_next(bool is_auto)
{
    if (s_pl.current + 1 >= s_pl.count) {
        if (is_auto) {
            // When all songs play naturally to the end and the entire playlist finishes, stop playback and reset to the first track
            ESP_LOGI(TAG, "Playlist finished, stopped at first track");
            s_pl.current = 0;
            s_playing = false;
            s_paused = false;
            ctrl_send_stop();
        } else {
            // When manually long-pressed, already at the last track, ignore and let the current song continue playing
            ESP_LOGI(TAG, "Already last track [%d/%d], ignoring",
                     s_pl.current + 1, s_pl.count);
        }
        return;
    }
    s_pl.current++;
    ESP_LOGI(TAG, "→ Next [%d/%d]", s_pl.current + 1, s_pl.count);
    pl_play_current();
    ctrl_send_next();
}

// ========== Playback Control ==========
static void toggle_play_pause(void)
{
    if (!s_playing)
    {
        pl_play_current();
    }
    else
    {
        if (s_paused)
        {
            audio_player_resume();
            ctrl_send_play();
        }
        else
        {
            audio_player_pause();
            ctrl_send_pause();
        }
    }
}
static void vol_up(void)
{
    s_vol = (s_vol + VOLUME_STEP > MAX_VOLUME) ? MAX_VOLUME : s_vol + VOLUME_STEP;
    if (s_spk)
        uac_host_device_set_volume(s_spk, s_vol);
    ctrl_send_volume(s_vol);
    ESP_LOGI(TAG, "Vol: %d%%", s_vol);
}
static void vol_down(void)
{
    s_vol = (s_vol < VOLUME_STEP) ? 0 : s_vol - VOLUME_STEP;
    if (s_spk)
        uac_host_device_set_volume(s_spk, s_vol);
    ctrl_send_volume(s_vol);
    ESP_LOGI(TAG, "Vol: %d%%", s_vol);
}
static void auto_reset_cb(TimerHandle_t t)
{
    ESP_LOGW(TAG, "Auto-reset triggered after 2 minutes of pause");
    // nvs_handle_t nvs;
    // nvs_open("app", NVS_READWRITE, &nvs);
    // nvs_set_u8(nvs, "auto_play", 1);  // 告诉下次启动：自动播放
    // nvs_commit(nvs);
    // nvs_close(nvs);
    esp_restart();
}

// ========== Audio Player Callback ==========
static esp_err_t _mute_fn(AUDIO_PLAYER_MUTE_SETTING s)
{
    if (!s_spk)
        return ESP_ERR_INVALID_STATE;
    if (s == AUDIO_PLAYER_UNMUTE)
    {
        uac_host_device_set_volume(s_spk, s_vol);
        uac_host_device_set_mute(s_spk, false);
    }
    else
    {
        uac_host_device_set_mute(s_spk, true);
    }
    return ESP_OK;
}
static esp_err_t _write_fn(void *buf, size_t len, size_t *written, uint32_t timeout_ms)
{
    *written = 0;
    if (!s_spk)
        return ESP_ERR_INVALID_STATE;
    esp_err_t r = uac_host_device_write(s_spk, buf, len, timeout_ms);
    if (r == ESP_OK)
        *written = len;
    if (s_i2s_tx)
    {
        size_t i2s_written = 0;
        i2s_channel_write(s_i2s_tx, buf, len, &i2s_written, pdMS_TO_TICKS(I2S_TX_TIMEOUT_MS));
    }
    return r;
}
static esp_err_t _clk_fn(uint32_t rate, uint32_t bits, i2s_slot_mode_t ch)
{
    if (!s_spk)
        return ESP_ERR_INVALID_STATE;
    if (rate == s_freq && bits == s_bits && ch == s_ch)
        return ESP_OK;
    ESP_LOGI(TAG, "Reconfig: %" PRIu32 "Hz %" PRIu32 "bit ch=%d", rate, bits, ch);
    uac_host_device_stop(s_spk);
    s_freq = rate;
    s_bits = bits;
    s_ch = ch;
    i2s_tx_init(rate, bits, ch);
    const uac_host_stream_config_t stm = {
        .channels = ch,
        .bit_resolution = bits,
        .sample_freq = rate,
    };
    vTaskDelay(pdMS_TO_TICKS(30));
    return uac_host_device_start(s_spk, &stm);
}

// Modified callback: directly call pl_next() on IDLE (same as working standalone code)
static void _player_cb(audio_player_cb_ctx_t *ctx)
{
    q_msg_t m = {.grp = EG_APP};
    switch (ctx->audio_event)
    {
    case AUDIO_PLAYER_CALLBACK_EVENT_IDLE:
        // s_stopping is set by pl_play_current() before calling audio_player_stop().
        // That stop() call itself triggers this IDLE callback; we must ignore it
        // to prevent a re-entrant AE_NEXT_TRACK being enqueued while a track
        // switch is already in progress (which causes the spinlock_acquire crash).
        if (s_stopping)
        {
            // Triggered by our own audio_player_stop() in pl_play_current().
            // audio_task has exited file I/O; signal fclose gate.
            // Do NOT enqueue AE_NEXT_TRACK here to avoid re-entrant crash.
            ESP_LOGI(TAG, "IDLE: audio_task done, signaling fclose gate");
            xTimerChangePeriod(s_idle_timer, pdMS_TO_TICKS(10), 0);
            xTimerStart(s_idle_timer, 0);
            break;
        }
        ESP_LOGI(TAG, "Track finished, queueing next");
        m.app.type = AE_NEXT_TRACK;
        xQueueSend(s_q, &m, 0);
        break;
    case AUDIO_PLAYER_CALLBACK_EVENT_PLAYING:
        ESP_LOGI(TAG, "Playing");
        s_playing = true;
        s_paused = false;
        xTimerStop(s_reset_timer, 0);
        if (s_spk)
            uac_host_device_resume(s_spk);
        break;
    case AUDIO_PLAYER_CALLBACK_EVENT_PAUSE:
        ESP_LOGI(TAG, "Paused");
        s_paused = true;
        xTimerStart(s_reset_timer, 0);
        break;
    default:
        break;
    }
}

static void sync_task(void *arg)
{
    while (1)
    {
        // 每 2 秒强制同步一次状态给从机
        if (s_playing)
        {
            if (s_paused)
                ctrl_send_pause();
            else
                ctrl_send_play();
        }
        else
        {
            ctrl_send_stop();
        }
        // 同步音量
        ctrl_send_volume(s_vol);

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// ========== UAC Callback ==========
static void uac_dev_cb(uac_host_device_handle_t h, const uac_host_device_event_t e, void *a)
{
    if (e == UAC_HOST_DRIVER_EVENT_DISCONNECTED)
    {
        s_spk = NULL;
        audio_player_stop();
        s_playing = s_paused = false;
        uac_host_device_close(h);
        return;
    }
    q_msg_t m = {.grp = EG_UAC_DEV, .dev.h = h, .dev.ev = e};
    xQueueSend(s_q, &m, 0);
}
static void uac_drv_cb(uint8_t addr, uint8_t iface, const uac_host_driver_event_t e, void *a)
{
    q_msg_t m = {.grp = EG_UAC_DRV, .drv.addr = addr, .drv.iface = iface, .drv.ev = e};
    xQueueSend(s_q, &m, 0);
}

// ========== USB Host Task ==========
static void usb_task(void *arg)
{
    const usb_host_config_t hcfg = {.skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1};
    ESP_ERROR_CHECK(usb_host_install(&hcfg));
    xTaskNotifyGive(arg);
    uint32_t flags;
    while (usb_host_lib_handle_events(portMAX_DELAY, &flags) == ESP_OK)
    {
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS)
        {
            usb_host_device_free_all();
            break;
        }
    }
    usb_host_uninstall();
    vTaskDelete(NULL);
}

// ========== UAC Event Loop ==========
static void uac_task(void *arg)
{
    // 从参数取出 auto_play 标志位
    // uint8_t auto_play = (uint8_t)(uint32_t)arg;

    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uac_host_driver_config_t dcfg = {
        .create_background_task = true,
        .task_priority = UAC_TASK_PRI,
        .stack_size = 4096,
        .core_id = 0,
        .callback = uac_drv_cb,
    };
    ESP_ERROR_CHECK(uac_host_install(&dcfg));
    q_msg_t m;
    while (xQueueReceive(s_q, &m, portMAX_DELAY))
    {
        if (m.grp == EG_UAC_DRV)
        {
            if (m.drv.ev == UAC_HOST_DRIVER_EVENT_TX_CONNECTED)
            {
                uac_host_device_handle_t h = NULL;
                const uac_host_device_config_t dc = {
                    .addr = m.drv.addr,
                    .iface_num = m.drv.iface,
                    .buffer_size = 16000,
                    .buffer_threshold = 4000,
                    .callback = uac_dev_cb,
                };
                ESP_ERROR_CHECK(uac_host_device_open(&dc, &h));
                uac_host_printf_device_param(h);
                const uac_host_stream_config_t stm = {
                    .channels = s_ch,
                    .bit_resolution = s_bits,
                    .sample_freq = s_freq,
                };
                ESP_ERROR_CHECK(uac_host_device_start(h, &stm));
                s_spk = h;
                uac_host_device_set_volume(h, s_vol);
                i2s_tx_init(s_freq, s_bits, s_ch);
                // if(auto_play){
                //     ESP_LOGI(TAG, "Auto-play: starting from first track");
                //     s_pl.current = 0;
                //     pl_play_current();
                // }else{
                s_playing = false;
                s_paused = false;
                ESP_LOGI(TAG, "Ready, press PLAY/PAUSE to start");
                // }                
            }
        }
        else if (m.grp == EG_UAC_DEV)
        {
            if (m.dev.ev == UAC_HOST_DRIVER_EVENT_DISCONNECTED)
            {
                s_freq = DEFAULT_FREQ;
                s_bits = DEFAULT_BITS;
                s_ch = DEFAULT_CH;
            }
        }
        else if (m.grp == EG_APP)
        {
            switch (m.app.type)
            {
            case AE_BTN_PLAY_PAUSE:
                toggle_play_pause();
                break;
            case AE_BTN_VOL_UP:
                vol_up();
                break;
            case AE_BTN_VOL_DOWN:
                vol_down();
                break;
            case AE_NEXT_TRACK:
                pl_next(true);
                break;
            case AE_BTN_NEXT_TRACK:
                pl_next(false);
                break;
            case AE_AUTO_RESET:
                esp_restart();
                break;
            default:
                break;
            }
        }
    }
    uac_host_uninstall();
}

// ========== Button Task ==========
static void btn_task(void *arg)
{
    const uint8_t pins[3] = {BTN_PLAY_PAUSE, BTN_VOL_UP, BTN_VOL_DOWN};
    const app_ev_t evts[3] = {AE_BTN_PLAY_PAUSE, AE_BTN_VOL_UP, AE_BTN_VOL_DOWN};
    gpio_config_t gc = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BTN_PLAY_PAUSE) | (1ULL << BTN_VOL_UP) | (1ULL << BTN_VOL_DOWN),
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&gc);
    struct
    {
        bool pressed;
        uint32_t t;
        bool long_fired;
    } st[3] = {0};
    while (1)
    {
        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        for (int i = 0; i < 3; i++)
        {
            bool cur = (gpio_get_level(pins[i]) == 0);
            if (cur && !st[i].pressed)
            {
                st[i].pressed = true;
                st[i].t = now;
                st[i].long_fired = false;
            }
            else if (cur && st[i].pressed && !st[i].long_fired && (now - st[i].t) >= BTN_LONG_MS)
            {
                st[i].long_fired = true;
                // Long press on play/pause -> next track (must go through queue, not direct call)
                if (i == 0)
                {
                    q_msg_t m = {.grp = EG_APP, .app.type = AE_BTN_NEXT_TRACK};
                    xQueueSend(s_q, &m, 0);
                }
                else
                {
                    q_msg_t m = {.grp = EG_APP, .app.type = evts[i]};
                    xQueueSend(s_q, &m, 0);
                }
            }
            else if (!cur && st[i].pressed)
            {
                uint32_t dur = now - st[i].t;
                st[i].pressed = false;
                if (dur >= BTN_DEBOUNCE_MS && !st[i].long_fired)
                {
                    q_msg_t m = {.grp = EG_APP, .app.type = evts[i]};
                    xQueueSend(s_q, &m, 0);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BTN_SCAN_MS));
    }
}

// ========== LED Indicator Task ==========
static void led_task(void *arg)
{
    bool blink = false;
    while (1)
    {
    #if USE_EXTERNAL_LED
        if (s_playing && !s_paused) {
            blink = !blink;
            blink ? led_on() : led_off();   
        } else {
            led_on();   
        }
    #else
        if (s_playing && !s_paused)
        {
            blink = !blink;
            led_color(0, blink ? 255 : 40, 0);
        }
        else if (s_paused)
        {
            led_color(0, 0, 255);
        }
        else
        {
            led_color(255, 0, 0);
        }
    #endif
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// ========== Main Function ==========
void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // nvs_handle_t nvs;
    // nvs_open("app", NVS_READWRITE, &nvs);
    // uint8_t auto_play = 0;
    // nvs_get_u8(nvs, "auto_play", &auto_play); // 读不到默认0=待机
    // nvs_set_u8(nvs, "auto_play", 0);          // 清掉标志位，下次上电就是待机
    // nvs_commit(nvs);
    // nvs_close(nvs);
    // ESP_LOGI(TAG, "auto_play flag = %d", auto_play);

    s_q = xQueueCreate(24, sizeof(q_msg_t));
    s_idle_sem = xSemaphoreCreateBinary();
    s_idle_timer = xTimerCreate("idle_gate", pdMS_TO_TICKS(10), pdFALSE, NULL, idle_timer_cb);
    assert(s_q);
    s_reset_timer = xTimerCreate("rst", pdMS_TO_TICKS(AUTO_RESET_MS), pdFALSE, NULL, auto_reset_cb);
    assert(s_reset_timer);
    led_init();
    led_off();
    if (sd_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "SD failed, reboot");
        vTaskDelay(pdMS_TO_TICKS(5000));
        esp_restart();
    }
    pl_scan();
    if (s_pl.count == 0)
        led_off();
    ctrl_init();
    audio_player_config_t apc = {
        .mute_fn = _mute_fn,
        .write_fn = _write_fn,
        .clk_set_fn = _clk_fn,
        .priority = 1,
    };
    audio_player_new(apc);
    audio_player_callback_register(_player_cb, NULL);
    TaskHandle_t uac_hdl = NULL;
    xTaskCreatePinnedToCore(uac_task, "uac", 4096, NULL, USER_TASK_PRI, &uac_hdl, 0);
    xTaskCreatePinnedToCore(usb_task, "usb", 4096, uac_hdl, USB_HOST_TASK_PRI, NULL, 0);
    xTaskCreate(btn_task, "btn", 3072, NULL, 3, NULL);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
    xTaskCreate(sync_task, "sync", 2048, NULL, 1, NULL);
    ESP_LOGI(TAG, "Device1 Master ready, %d MP3 files", s_pl.count);
    while (1)
        vTaskDelay(pdMS_TO_TICKS(1000));
}
