#include <stdio.h>
#include <string.h>

#include "bsp_display.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

#define LCD_W 172
#define LCD_H 320
#define WIFI_SCAN_MAX_APS 64
#define BT_SCAN_WINDOW_MS 1000
#define BT_UNIQUE_TRACK_MAX 128

static const char *TAG = "LOAD_MON";

static esp_lcd_panel_io_handle_t s_io_handle = NULL;
static esp_lcd_panel_handle_t s_panel_handle = NULL;
static uint16_t s_framebuffer[LCD_W * LCD_H];
static SemaphoreHandle_t s_stats_mutex;
static uint8_t s_ble_addr_type;

typedef struct {
    int load_percent;
    int strongest_rssi;
    int avg_rssi;
    uint16_t ap_count;
    uint16_t unique_channels;
    int top_ch[3];
    int top_hits[3];
    esp_err_t last_error;
} wifi_stats_t;

typedef struct {
    int load_percent;
    uint16_t adv_per_sec;
    uint16_t unique_devices;
    char state[16];
    esp_err_t last_error;
} bt_stats_t;

static wifi_stats_t s_wifi_stats;
static bt_stats_t s_bt_stats;
static int64_t s_bt_window_start_us;
static uint32_t s_bt_adv_count;
static uint8_t s_bt_unique_addrs[BT_UNIQUE_TRACK_MAX][6];
static size_t s_bt_unique_count;

static const uint8_t font_digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}
};

static const uint8_t font_percent[5] = {0x63,0x13,0x08,0x64,0x63};
static const uint8_t font_dash[5] = {0x08,0x08,0x08,0x08,0x08};
static const uint8_t font_colon[5] = {0x00,0x36,0x36,0x00,0x00};
static const uint8_t font_dot[5] = {0x00,0x60,0x60,0x00,0x00};
static const uint8_t font_slash[5] = {0x20,0x10,0x08,0x04,0x02};
static const uint8_t font_space[5] = {0x00,0x00,0x00,0x00,0x00};

static const uint8_t font_letters[][5] = {
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

static void draw_pixel(int x, int y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= LCD_W || y >= LCD_H) {
        return;
    }
    s_framebuffer[y * LCD_W + x] = color;
}

static void clear_screen(uint16_t color)
{
    size_t i;
    for (i = 0; i < LCD_W * LCD_H; ++i) {
        s_framebuffer[i] = color;
    }
}

static void draw_glyph(int x, int y, const uint8_t glyph[5], uint16_t fg, uint16_t bg)
{
    int col;
    int row;
    for (col = 0; col < 5; ++col) {
        for (row = 0; row < 7; ++row) {
            draw_pixel(x + col, y + row, (glyph[col] & (1 << row)) ? fg : bg);
        }
    }
    for (row = 0; row < 7; ++row) {
        draw_pixel(x + 5, y + row, bg);
    }
}

static void draw_glyph_scaled(int x, int y, const uint8_t glyph[5], uint16_t fg, uint16_t bg, int scale)
{
    int col;
    int row;
    int sx;
    int sy;
    if (scale < 1) {
        scale = 1;
    }
    for (col = 0; col < 6; ++col) {
        uint8_t col_bits = (col < 5) ? glyph[col] : 0;
        for (row = 0; row < 7; ++row) {
            uint16_t color = (col_bits & (1 << row)) ? fg : bg;
            for (sx = 0; sx < scale; ++sx) {
                for (sy = 0; sy < scale; ++sy) {
                    draw_pixel(x + col * scale + sx, y + row * scale + sy, color);
                }
            }
        }
    }
}

static void draw_char(int x, int y, char c, uint16_t fg, uint16_t bg)
{
    if (c >= '0' && c <= '9') {
        draw_glyph(x, y, font_digits[c - '0'], fg, bg);
    } else if (c >= 'A' && c <= 'Z') {
        draw_glyph(x, y, font_letters[c - 'A'], fg, bg);
    } else if (c == '%') {
        draw_glyph(x, y, font_percent, fg, bg);
    } else if (c == '-') {
        draw_glyph(x, y, font_dash, fg, bg);
    } else if (c == ':') {
        draw_glyph(x, y, font_colon, fg, bg);
    } else if (c == '.') {
        draw_glyph(x, y, font_dot, fg, bg);
    } else if (c == '/') {
        draw_glyph(x, y, font_slash, fg, bg);
    } else {
        draw_glyph(x, y, font_space, fg, bg);
    }
}

static void draw_char_scaled(int x, int y, char c, uint16_t fg, uint16_t bg, int scale)
{
    if (c >= '0' && c <= '9') {
        draw_glyph_scaled(x, y, font_digits[c - '0'], fg, bg, scale);
    } else if (c >= 'A' && c <= 'Z') {
        draw_glyph_scaled(x, y, font_letters[c - 'A'], fg, bg, scale);
    } else if (c == '%') {
        draw_glyph_scaled(x, y, font_percent, fg, bg, scale);
    } else if (c == '-') {
        draw_glyph_scaled(x, y, font_dash, fg, bg, scale);
    } else if (c == ':') {
        draw_glyph_scaled(x, y, font_colon, fg, bg, scale);
    } else if (c == '.') {
        draw_glyph_scaled(x, y, font_dot, fg, bg, scale);
    } else if (c == '/') {
        draw_glyph_scaled(x, y, font_slash, fg, bg, scale);
    } else {
        draw_glyph_scaled(x, y, font_space, fg, bg, scale);
    }
}

static void draw_text(int x, int y, const char *text, uint16_t fg, uint16_t bg)
{
    size_t i;
    for (i = 0; text[i] != '\0'; ++i) {
        draw_char(x + (int)i * 6, y, text[i], fg, bg);
    }
}

static void draw_text_scaled(int x, int y, const char *text, uint16_t fg, uint16_t bg, int scale)
{
    size_t i;
    int step = 6 * scale;
    for (i = 0; text[i] != '\0'; ++i) {
        draw_char_scaled(x + (int)i * step, y, text[i], fg, bg, scale);
    }
}

static void flush_screen(void)
{
    esp_lcd_panel_draw_bitmap(s_panel_handle, 0, 0, LCD_W, LCD_H, s_framebuffer);
}

static void wifi_update_top_channels(const int channel_hits[15], wifi_stats_t *stats)
{
    int pos;
    int ch;
    int move;
    for (pos = 0; pos < 3; ++pos) {
        stats->top_ch[pos] = 0;
        stats->top_hits[pos] = 0;
    }
    for (ch = 1; ch <= 13; ++ch) {
        int hits = channel_hits[ch];
        for (pos = 0; pos < 3; ++pos) {
            if (hits > stats->top_hits[pos]) {
                for (move = 2; move > pos; --move) {
                    stats->top_hits[move] = stats->top_hits[move - 1];
                    stats->top_ch[move] = stats->top_ch[move - 1];
                }
                stats->top_hits[pos] = hits;
                stats->top_ch[pos] = ch;
                break;
            }
        }
    }
}

static esp_err_t wifi_collect(wifi_stats_t *stats)
{
    wifi_scan_config_t scan_cfg = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = {
            .min = 0,
            .max = 0
        }
    };
    wifi_ap_record_t records[WIFI_SCAN_MAX_APS];
    uint16_t count = WIFI_SCAN_MAX_APS;
    int channel_hits[15] = {0};
    int32_t rssi_sum = 0;
    int strongest = -127;
    uint16_t i;
    int ch;
    float load;
    float density;
    float spread;
    float signal;

    memset(stats, 0, sizeof(*stats));
    stats->strongest_rssi = -127;
    stats->avg_rssi = -127;

    ESP_RETURN_ON_ERROR(esp_wifi_scan_start(&scan_cfg, true), TAG, "wifi scan start failed");
    ESP_RETURN_ON_ERROR(esp_wifi_scan_get_ap_records(&count, records), TAG, "wifi scan read failed");

    stats->ap_count = count;
    for (i = 0; i < count; ++i) {
        uint8_t primary = records[i].primary;
        if (primary >= 1 && primary <= 13) {
            channel_hits[primary]++;
        }
        if (records[i].rssi > strongest) {
            strongest = records[i].rssi;
        }
        rssi_sum += records[i].rssi;
    }
    stats->strongest_rssi = strongest;
    if (count > 0) {
        stats->avg_rssi = (int)(rssi_sum / (int32_t)count);
    }

    for (ch = 1; ch <= 13; ++ch) {
        if (channel_hits[ch] > 0) {
            stats->unique_channels++;
        }
    }

    density = ((float)count) / 30.0f;
    spread = ((float)stats->unique_channels) / 26.0f;
    signal = 0.0f;
    if (stats->strongest_rssi > -60) {
        signal = 0.12f;
    } else if (stats->strongest_rssi > -70) {
        signal = 0.06f;
    }
    load = density + spread + signal;
    if (load > 1.0f) {
        load = 1.0f;
    }
    stats->load_percent = (int)(load * 100.0f + 0.5f);
    wifi_update_top_channels(channel_hits, stats);
    stats->last_error = ESP_OK;
    return ESP_OK;
}

static void wifi_scan_task(void *arg)
{
    (void)arg;
    while (true) {
        wifi_stats_t next;
        esp_err_t err = wifi_collect(&next);
        if (err != ESP_OK) {
            memset(&next, 0, sizeof(next));
            next.last_error = err;
        }
        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        s_wifi_stats = next;
        xSemaphoreGive(s_stats_mutex);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static bool bt_addr_seen(const uint8_t addr[6])
{
    size_t i;
    for (i = 0; i < s_bt_unique_count; ++i) {
        if (memcmp(s_bt_unique_addrs[i], addr, 6) == 0) {
            return true;
        }
    }
    return false;
}

static void bt_start_window(void)
{
    s_bt_window_start_us = esp_timer_get_time();
    s_bt_adv_count = 0;
    s_bt_unique_count = 0;
    memset(s_bt_unique_addrs, 0, sizeof(s_bt_unique_addrs));
}

static int bt_gap_event(struct ble_gap_event *event, void *arg);

static int bt_start_scan(uint32_t duration_ms)
{
    struct ble_gap_disc_params params = {
        .itvl = 0x0010,
        .window = 0x0010,
        .filter_duplicates = 0,
        .passive = 0,
    };
    return ble_gap_disc(s_ble_addr_type, duration_ms, &params, bt_gap_event, NULL);
}

static int bt_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        const uint8_t *addr = event->disc.addr.val;
        s_bt_adv_count++;
        if (!bt_addr_seen(addr) && s_bt_unique_count < BT_UNIQUE_TRACK_MAX) {
            memcpy(s_bt_unique_addrs[s_bt_unique_count], addr, 6);
            s_bt_unique_count++;
        }
        return 0;
    }
    default:
        return 0;
    }
}

static void bt_metrics_task(void *arg)
{
    (void)arg;
    while (true) {
        int64_t now_us = esp_timer_get_time();
        uint32_t elapsed_ms = (uint32_t)((now_us - s_bt_window_start_us) / 1000);
        bt_stats_t next = {0};
        if (elapsed_ms == 0) {
            elapsed_ms = BT_SCAN_WINDOW_MS;
        }
        next.adv_per_sec = (uint16_t)((s_bt_adv_count * 1000U) / elapsed_ms);
        next.unique_devices = (uint16_t)s_bt_unique_count;
        {
            float adv_score = ((float)next.adv_per_sec) / 80.0f;
            float unique_score = ((float)next.unique_devices) / 40.0f;
            float load = (adv_score + unique_score) * 50.0f;
            if (load > 100.0f) {
                load = 100.0f;
            }
            next.load_percent = (int)(load + 0.5f);
        }
        next.last_error = ESP_OK;
        strncpy(next.state, "SCAN", sizeof(next.state) - 1);

        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        if (strncmp(s_bt_stats.state, "ERR", 3) == 0) {
            next.last_error = s_bt_stats.last_error;
            strncpy(next.state, "ERR", sizeof(next.state) - 1);
        }
        s_bt_stats = next;
        xSemaphoreGive(s_stats_mutex);

        bt_start_window();
        vTaskDelay(pdMS_TO_TICKS(BT_SCAN_WINDOW_MS));
    }
}

static void bt_on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &s_ble_addr_type);
    if (rc != 0) {
        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        s_bt_stats.last_error = ESP_FAIL;
        strncpy(s_bt_stats.state, "ERR", sizeof(s_bt_stats.state) - 1);
        xSemaphoreGive(s_stats_mutex);
        return;
    }
    xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
    strncpy(s_bt_stats.state, "SCAN", sizeof(s_bt_stats.state) - 1);
    s_bt_stats.last_error = ESP_OK;
    xSemaphoreGive(s_stats_mutex);
    bt_start_window();
    rc = bt_start_scan(BLE_HS_FOREVER);
    if (rc != 0) {
        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        s_bt_stats.last_error = ESP_FAIL;
        strncpy(s_bt_stats.state, "ERR", sizeof(s_bt_stats.state) - 1);
        xSemaphoreGive(s_stats_mutex);
    }
}

static void bt_host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static esp_err_t bt_monitor_init(void)
{
    ESP_RETURN_ON_ERROR(nimble_port_init(), TAG, "nimble port init failed");
    ble_hs_cfg.sync_cb = bt_on_sync;
    nimble_port_freertos_init(bt_host_task);
    return ESP_OK;
}

static esp_err_t wifi_monitor_init(void)
{
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    static esp_netif_t *sta_netif;
    esp_err_t err;

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    if (sta_netif == NULL) {
        sta_netif = esp_netif_create_default_wifi_sta();
        if (sta_netif == NULL) {
            return ESP_FAIL;
        }
    }
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "wifi storage failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "wifi mode failed");
    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    return ESP_OK;
}

static void display_task(void *arg)
{
    const uint16_t bg = rgb565(0, 0, 0);
    const uint16_t fg = rgb565(238, 243, 248);
    const uint16_t accent = rgb565(69, 198, 161);
    const int scale = 2;
    char line[96];
    wifi_stats_t wifi;
    bt_stats_t bt;
    (void)arg;

    while (true) {
        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        wifi = s_wifi_stats;
        bt = s_bt_stats;
        xSemaphoreGive(s_stats_mutex);

        clear_screen(bg);
        draw_text_scaled(8, 12, "WIFI+BT LOAD", accent, bg, scale);

        snprintf(line, sizeof(line), "WIFI 2.4 %d%%", wifi.load_percent);
        draw_text_scaled(8, 48, line, fg, bg, scale);
        snprintf(line, sizeof(line), "APS %u CH %u", (unsigned int)wifi.ap_count, (unsigned int)wifi.unique_channels);
        draw_text_scaled(8, 72, line, fg, bg, scale);
        snprintf(line, sizeof(line), "RSSI %d/%d", wifi.strongest_rssi, wifi.avg_rssi);
        draw_text_scaled(8, 96, line, fg, bg, scale);

        snprintf(line, sizeof(line), "BT LOAD %d%%", bt.load_percent);
        draw_text_scaled(8, 136, line, accent, bg, scale);
        snprintf(line, sizeof(line), "ADV %u DEV %u", (unsigned int)bt.adv_per_sec, (unsigned int)bt.unique_devices);
        draw_text_scaled(8, 160, line, fg, bg, scale);
        snprintf(line, sizeof(line), "STATE %s", bt.state[0] ? bt.state : "INIT");
        draw_text_scaled(8, 184, line, fg, bg, scale);

        flush_screen();
        ESP_LOGI(TAG, "WIFI24=%d%% AP=%u UNI_CH=%u RSSI_S=%d RSSI_A=%d | BT=%d%% ADV_S=%u UNI=%u STATE=%s",
                 wifi.load_percent,
                 (unsigned int)wifi.ap_count,
                 (unsigned int)wifi.unique_channels,
                 wifi.strongest_rssi,
                 wifi.avg_rssi,
                 bt.load_percent,
                 (unsigned int)bt.adv_per_sec,
                 (unsigned int)bt.unique_devices,
                 bt.state[0] ? bt.state : "INIT");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    esp_err_t err;

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    s_stats_mutex = xSemaphoreCreateMutex();
    if (s_stats_mutex == NULL) {
        ESP_LOGE(TAG, "stats mutex alloc failed");
        return;
    }
    memset(&s_wifi_stats, 0, sizeof(s_wifi_stats));
    memset(&s_bt_stats, 0, sizeof(s_bt_stats));
    strncpy(s_bt_stats.state, "INIT", sizeof(s_bt_stats.state) - 1);

    bsp_display_init(&s_io_handle, &s_panel_handle, LCD_W * LCD_H * sizeof(uint16_t));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel_handle, 34, 0));
    bsp_display_brightness_init();
    bsp_display_set_brightness(100);

    ESP_ERROR_CHECK(wifi_monitor_init());
    ESP_ERROR_CHECK(bt_monitor_init());

    xTaskCreate(wifi_scan_task, "wifi_scan_task", 8192, NULL, 5, NULL);
    xTaskCreate(bt_metrics_task, "bt_metrics_task", 4096, NULL, 5, NULL);
    xTaskCreate(display_task, "display_task", 12288, NULL, 4, NULL);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}
