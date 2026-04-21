#include <stdio.h>
#include <string.h>

#include "bsp_display.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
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
#include "host/ble_hs_adv.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

#define LCD_W 172
#define LCD_H 320
#define SAFE_X 6
#define SAFE_Y 8
#define WIFI_SCAN_MAX_APS 64
#define WIFI_DEVICE_MAX 32
#define WIFI_CLIENT_MAX 48
#define BT_DEVICE_MAX 48
#define BT_SCAN_WINDOW_MS 1000
#define BT_UNIQUE_TRACK_MAX 128
#define TOUCH_I2C_PORT 0
#define TOUCH_PIN_SDA GPIO_NUM_42
#define TOUCH_PIN_SCL GPIO_NUM_41
#define TOUCH_I2C_ADDR 0x63
#define LIST_LINES_PER_PAGE 14

static const char *TAG = "LOAD_MON";

static esp_lcd_panel_io_handle_t s_io_handle = NULL;
static esp_lcd_panel_handle_t s_panel_handle = NULL;
static uint16_t s_framebuffer[LCD_W * LCD_H];
static SemaphoreHandle_t s_stats_mutex;
static uint8_t s_ble_addr_type;
static i2c_master_bus_handle_t s_touch_i2c_bus;
static i2c_master_dev_handle_t s_touch_i2c_dev;
static bool s_touch_ready;
static uint8_t s_sta_mac[6];
static portMUX_TYPE s_wifi_client_lock = portMUX_INITIALIZER_UNLOCKED;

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

typedef struct {
    char name[24];
    int rssi;
} wifi_device_t;

typedef struct {
    uint8_t mac[6];
    int rssi;
    uint32_t seen;
} wifi_client_t;

typedef struct {
    uint8_t addr[6];
    char name[24];
    int rssi;
    uint32_t seen;
} bt_device_t;

static wifi_stats_t s_wifi_stats;
static bt_stats_t s_bt_stats;
static wifi_device_t s_wifi_devices[WIFI_DEVICE_MAX];
static wifi_client_t s_wifi_clients[WIFI_CLIENT_MAX];
static bt_device_t s_bt_devices[BT_DEVICE_MAX];
static size_t s_wifi_device_count;
static size_t s_wifi_client_count;
static size_t s_bt_device_count;
static size_t s_view_page;
static uint32_t s_wifi_client_seen_counter;
static uint32_t s_bt_seen_counter;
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

static char normalize_char(char c)
{
    if (c >= 'a' && c <= 'z') {
        return (char)(c - ('a' - 'A'));
    }
    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) {
        return c;
    }
    if (c == ' ' || c == '-' || c == ':' || c == '.' || c == '/' || c == '%') {
        return c;
    }
    return '-';
}

static void copy_normalized_text(char *dst, size_t dst_len, const char *src, size_t src_len)
{
    size_t i;
    if (dst_len == 0) {
        return;
    }
    for (i = 0; i + 1 < dst_len && i < src_len && src[i] != '\0'; ++i) {
        dst[i] = normalize_char(src[i]);
    }
    dst[i] = '\0';
}

static size_t list_page_count(size_t item_count)
{
    size_t pages = (item_count + LIST_LINES_PER_PAGE - 1) / LIST_LINES_PER_PAGE;
    if (pages == 0) {
        pages = 1;
    }
    return pages;
}

static void sort_wifi_devices(wifi_device_t *list, size_t count)
{
    size_t i;
    size_t j;
    for (i = 1; i < count; ++i) {
        wifi_device_t key = list[i];
        j = i;
        while (j > 0 && list[j - 1].rssi < key.rssi) {
            list[j] = list[j - 1];
            --j;
        }
        list[j] = key;
    }
}

static void sort_bt_devices(bt_device_t *list, size_t count)
{
    size_t i;
    size_t j;
    for (i = 1; i < count; ++i) {
        bt_device_t key = list[i];
        j = i;
        while (j > 0 && list[j - 1].rssi < key.rssi) {
            list[j] = list[j - 1];
            --j;
        }
        list[j] = key;
    }
}

static void sort_wifi_clients(wifi_client_t *list, size_t count)
{
    size_t i;
    size_t j;
    for (i = 1; i < count; ++i) {
        wifi_client_t key = list[i];
        j = i;
        while (j > 0 && list[j - 1].rssi < key.rssi) {
            list[j] = list[j - 1];
            --j;
        }
        list[j] = key;
    }
}

static const char *wifi_vendor_name(const uint8_t mac[6])
{
    uint32_t oui = ((uint32_t)mac[0] << 16) | ((uint32_t)mac[1] << 8) | mac[2];
    if ((mac[0] & 0x02) != 0) {
        return "RANDOM";
    }
    switch (oui) {
    case 0xA4B197:
    case 0xC89AB7:
    case 0x8C8590:
        return "APPLE";
    case 0xE4F14C:
    case 0x7CFD6B:
        return "SAMSUNG";
    case 0xF4F5E8:
    case 0xD46E0E:
        return "XIAOMI";
    case 0x3C5A37:
    case 0x2C3AE8:
        return "GOOGLE";
    case 0x70A8D3:
    case 0xE8B470:
        return "HUAWEI";
    case 0x60A44C:
    case 0xA44CC8:
        return "OPPO";
    default:
        return "CLIENT";
    }
}

static const char *bt_company_name(uint16_t company_id)
{
    switch (company_id) {
    case 0x004C:
        return "APPLE";
    case 0x0006:
        return "MICROSOFT";
    case 0x0075:
        return "SAMSUNG";
    case 0x000F:
        return "BROADCOM";
    case 0x0131:
        return "XIAOMI";
    case 0x00E0:
        return "GOOGLE";
    case 0x000A:
        return "CSR";
    default:
        return NULL;
    }
}

typedef struct {
    uint16_t frame_ctrl;
    uint16_t duration_id;
    uint8_t addr1[6];
    uint8_t addr2[6];
    uint8_t addr3[6];
    uint16_t seq_ctrl;
    uint8_t addr4[6];
} __attribute__((packed)) wifi_ieee80211_mac_hdr_t;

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
    c = normalize_char(c);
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
    if (scale <= 1) {
        draw_char(x, y, c, fg, bg);
        return;
    }
    c = normalize_char(c);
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
    wifi_device_t list[WIFI_DEVICE_MAX];
    size_t list_count = 0;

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

        if (list_count < WIFI_DEVICE_MAX) {
            char tmp_name[24];
            if (records[i].ssid[0] != '\0') {
                copy_normalized_text(tmp_name, sizeof(tmp_name), (const char *)records[i].ssid, sizeof(records[i].ssid));
            } else {
                snprintf(tmp_name, sizeof(tmp_name), "%02X:%02X:%02X",
                         records[i].bssid[3], records[i].bssid[4], records[i].bssid[5]);
            }
            copy_normalized_text(list[list_count].name, sizeof(list[list_count].name), tmp_name, sizeof(tmp_name));
            list[list_count].rssi = records[i].rssi;
            ++list_count;
        }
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
    sort_wifi_devices(list, list_count);
    xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
    memcpy(s_wifi_devices, list, sizeof(wifi_device_t) * list_count);
    s_wifi_device_count = list_count;
    xSemaphoreGive(s_stats_mutex);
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

static int wifi_client_find(const uint8_t mac[6])
{
    size_t i;
    for (i = 0; i < s_wifi_client_count; ++i) {
        if (memcmp(s_wifi_clients[i].mac, mac, 6) == 0) {
            return (int)i;
        }
    }
    return -1;
}

static int wifi_client_alloc_slot(void)
{
    size_t i;
    if (s_wifi_client_count < WIFI_CLIENT_MAX) {
        return (int)(s_wifi_client_count++);
    }
    size_t oldest = 0;
    for (i = 1; i < s_wifi_client_count; ++i) {
        if (s_wifi_clients[i].seen < s_wifi_clients[oldest].seen) {
            oldest = i;
        }
    }
    return (int)oldest;
}

static void wifi_client_update(const uint8_t mac[6], int rssi)
{
    int idx = wifi_client_find(mac);
    if (idx < 0) {
        idx = wifi_client_alloc_slot();
        memcpy(s_wifi_clients[idx].mac, mac, 6);
        s_wifi_clients[idx].rssi = rssi;
    } else if (rssi > s_wifi_clients[idx].rssi) {
        s_wifi_clients[idx].rssi = rssi;
    } else {
        s_wifi_clients[idx].rssi = (s_wifi_clients[idx].rssi * 3 + rssi) / 4;
    }
    s_wifi_clients[idx].seen = ++s_wifi_client_seen_counter;
}

static void wifi_promiscuous_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    const wifi_promiscuous_pkt_t *ppkt = (const wifi_promiscuous_pkt_t *)buf;
    const wifi_ieee80211_mac_hdr_t *hdr;
    uint16_t fc;
    bool to_ds;
    bool from_ds;
    const uint8_t *src;

    if (type != WIFI_PKT_DATA || ppkt == NULL) {
        return;
    }

    hdr = (const wifi_ieee80211_mac_hdr_t *)ppkt->payload;
    fc = hdr->frame_ctrl;
    to_ds = (fc & 0x0100U) != 0;
    from_ds = (fc & 0x0200U) != 0;
    if (!to_ds || from_ds) {
        return;
    }

    src = hdr->addr2;
    if ((src[0] & 0x01) != 0) {
        return;
    }
    if (memcmp(src, s_sta_mac, 6) == 0) {
        return;
    }

    portENTER_CRITICAL(&s_wifi_client_lock);
    wifi_client_update(src, ppkt->rx_ctrl.rssi);
    portEXIT_CRITICAL(&s_wifi_client_lock);
}

static int bt_find_device(const uint8_t addr[6])
{
    size_t i;
    for (i = 0; i < s_bt_device_count; ++i) {
        if (memcmp(s_bt_devices[i].addr, addr, 6) == 0) {
            return (int)i;
        }
    }
    return -1;
}

static int bt_alloc_device_slot(void)
{
    size_t i;
    if (s_bt_device_count < BT_DEVICE_MAX) {
        return (int)(s_bt_device_count++);
    }
    /* Replace oldest entry when table is full. */
    size_t oldest = 0;
    for (i = 1; i < s_bt_device_count; ++i) {
        if (s_bt_devices[i].seen < s_bt_devices[oldest].seen) {
            oldest = i;
        }
    }
    return (int)oldest;
}

static void bt_update_device(const uint8_t addr[6], int rssi, const char *name, size_t name_len, uint16_t company_id)
{
    char fallback[24];
    const char *company = bt_company_name(company_id);
    int idx = bt_find_device(addr);
    if (idx < 0) {
        idx = bt_alloc_device_slot();
        memcpy(s_bt_devices[idx].addr, addr, 6);
        snprintf(fallback, sizeof(fallback), "BT-%02X%02X", addr[1], addr[0]);
        copy_normalized_text(s_bt_devices[idx].name, sizeof(s_bt_devices[idx].name), fallback, sizeof(fallback));
    }
    s_bt_devices[idx].rssi = rssi;
    s_bt_devices[idx].seen = ++s_bt_seen_counter;

    if (name != NULL && name_len > 0) {
        copy_normalized_text(s_bt_devices[idx].name, sizeof(s_bt_devices[idx].name), name, name_len);
    } else if (company != NULL) {
        snprintf(fallback, sizeof(fallback), "%s-%02X%02X", company, addr[1], addr[0]);
        copy_normalized_text(s_bt_devices[idx].name, sizeof(s_bt_devices[idx].name), fallback, sizeof(fallback));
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
        struct ble_hs_adv_fields fields;
        const char *name_ptr = NULL;
        size_t name_len = 0;
        uint16_t company_id = 0;
        int parse_rc;
        const uint8_t *addr = event->disc.addr.val;

        parse_rc = ble_hs_adv_parse_fields(&fields, event->disc.data, event->disc.length_data);
        if (parse_rc == 0 && fields.name != NULL && fields.name_len > 0) {
            name_ptr = (const char *)fields.name;
            name_len = fields.name_len;
        }
        if (parse_rc == 0 && fields.mfg_data_len >= 2) {
            company_id = (uint16_t)fields.mfg_data[0] | ((uint16_t)fields.mfg_data[1] << 8);
        }

        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        s_bt_adv_count++;
        if (!bt_addr_seen(addr) && s_bt_unique_count < BT_UNIQUE_TRACK_MAX) {
            memcpy(s_bt_unique_addrs[s_bt_unique_count], addr, 6);
            s_bt_unique_count++;
        }
        bt_update_device(addr, event->disc.rssi, name_ptr, name_len, company_id);
        xSemaphoreGive(s_stats_mutex);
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
        uint32_t adv_count_snapshot;
        uint16_t unique_snapshot;
        bool keep_err = false;
        int64_t now_us = esp_timer_get_time();
        uint32_t elapsed_ms = (uint32_t)((now_us - s_bt_window_start_us) / 1000);
        bt_stats_t next = {0};
        if (elapsed_ms == 0) {
            elapsed_ms = BT_SCAN_WINDOW_MS;
        }

        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        adv_count_snapshot = s_bt_adv_count;
        unique_snapshot = (uint16_t)s_bt_unique_count;
        keep_err = (strncmp(s_bt_stats.state, "ERR", 3) == 0);
        bt_start_window();
        xSemaphoreGive(s_stats_mutex);

        next.adv_per_sec = (uint16_t)((adv_count_snapshot * 1000U) / elapsed_ms);
        next.unique_devices = unique_snapshot;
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
        if (keep_err) {
            next.last_error = s_bt_stats.last_error;
            strncpy(next.state, "ERR", sizeof(next.state) - 1);
        }
        s_bt_stats = next;
        xSemaphoreGive(s_stats_mutex);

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
    bt_start_window();
    xSemaphoreGive(s_stats_mutex);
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
    wifi_promiscuous_filter_t promisc_filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_DATA
    };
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
    ESP_RETURN_ON_ERROR(esp_wifi_get_mac(WIFI_IF_STA, s_sta_mac), TAG, "wifi get mac failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_promiscuous_filter(&promisc_filter), TAG, "wifi promisc filter failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_promiscuous_rx_cb(wifi_promiscuous_cb), TAG, "wifi promisc cb failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_promiscuous(true), TAG, "wifi promisc enable failed");
    return ESP_OK;
}

static esp_err_t touch_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = TOUCH_I2C_PORT,
        .scl_io_num = TOUCH_PIN_SCL,
        .sda_io_num = TOUCH_PIN_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = 1,
    };
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TOUCH_I2C_ADDR,
        .scl_speed_hz = 400000,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_touch_i2c_bus), TAG, "touch i2c bus init failed");
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_touch_i2c_bus, &dev_cfg, &s_touch_i2c_dev), TAG, "touch device add failed");
    s_touch_ready = true;
    return ESP_OK;
}

static bool touch_read_pressed(uint16_t *x, uint16_t *y)
{
    uint8_t reg = 0x01;
    uint8_t data[14] = {0};
    uint8_t points;
    esp_err_t err;

    if (!s_touch_ready || s_touch_i2c_dev == NULL) {
        return false;
    }

    err = i2c_master_transmit(s_touch_i2c_dev, &reg, 1, 20);
    if (err != ESP_OK) {
        return false;
    }
    err = i2c_master_receive(s_touch_i2c_dev, data, sizeof(data), 20);
    if (err != ESP_OK) {
        return false;
    }

    points = data[1] & 0x0F;
    if (points == 0) {
        return false;
    }

    if (x != NULL) {
        *x = (uint16_t)(((data[2] & 0x0F) << 8) | data[3]);
    }
    if (y != NULL) {
        *y = (uint16_t)(((data[4] & 0x0F) << 8) | data[5]);
    }
    return true;
}

static void touch_advance_page(void)
{
    size_t total_entries;
    size_t total_pages;

    portENTER_CRITICAL(&s_wifi_client_lock);
    total_entries = s_wifi_client_count;
    portEXIT_CRITICAL(&s_wifi_client_lock);

    xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
    total_entries += s_wifi_device_count + s_bt_device_count;
    total_pages = 1 + list_page_count(total_entries);
    s_view_page = (s_view_page + 1) % total_pages;
    xSemaphoreGive(s_stats_mutex);
}

static void touch_task(void *arg)
{
    bool was_pressed = false;
    int64_t last_touch_ms = 0;
    (void)arg;

    while (true) {
        uint16_t x = 0;
        uint16_t y = 0;
        bool pressed = touch_read_pressed(&x, &y);
        int64_t now_ms = esp_timer_get_time() / 1000;

        if (pressed && !was_pressed && (now_ms - last_touch_ms) > 250) {
            touch_advance_page();
            last_touch_ms = now_ms;
            ESP_LOGI(TAG, "touch x=%u y=%u -> page next", (unsigned int)x, (unsigned int)y);
        }

        was_pressed = pressed;
        vTaskDelay(pdMS_TO_TICKS(60));
    }
}

static void display_task(void *arg)
{
    const uint16_t bg = rgb565(0, 0, 0);
    const uint16_t fg = rgb565(238, 243, 248);
    const uint16_t accent = rgb565(69, 198, 161);
    const uint16_t dim = rgb565(140, 150, 160);
    const int scale_dashboard = 2;
    char line[96];
    wifi_stats_t wifi;
    bt_stats_t bt;
    wifi_device_t wifi_list[WIFI_DEVICE_MAX];
    wifi_client_t wifi_client_list[WIFI_CLIENT_MAX];
    bt_device_t bt_list[BT_DEVICE_MAX];
    size_t wifi_count;
    size_t wifi_client_count;
    size_t bt_count;
    size_t view_page;
    size_t total_entries;
    size_t list_pages;
    size_t total_pages;
    (void)arg;

    while (true) {
        xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
        wifi = s_wifi_stats;
        bt = s_bt_stats;
        wifi_count = s_wifi_device_count;
        bt_count = s_bt_device_count;
        memcpy(wifi_list, s_wifi_devices, sizeof(wifi_device_t) * wifi_count);
        memcpy(bt_list, s_bt_devices, sizeof(bt_device_t) * bt_count);
        view_page = s_view_page;
        xSemaphoreGive(s_stats_mutex);

        portENTER_CRITICAL(&s_wifi_client_lock);
        wifi_client_count = s_wifi_client_count;
        memcpy(wifi_client_list, s_wifi_clients, sizeof(wifi_client_t) * wifi_client_count);
        portEXIT_CRITICAL(&s_wifi_client_lock);

        sort_bt_devices(bt_list, bt_count);
        sort_wifi_clients(wifi_client_list, wifi_client_count);
        total_entries = wifi_client_count + bt_count + wifi_count;
        list_pages = list_page_count(total_entries);
        total_pages = 1 + list_pages;

        if (view_page >= total_pages) {
            view_page = 0;
            xSemaphoreTake(s_stats_mutex, portMAX_DELAY);
            s_view_page = 0;
            xSemaphoreGive(s_stats_mutex);
        }

        clear_screen(bg);

        if (view_page == 0) {
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 4, "WIFI+BT LOAD", accent, bg, scale_dashboard);

            snprintf(line, sizeof(line), "WIFI 2.4 %d%%", wifi.load_percent);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 40, line, fg, bg, scale_dashboard);
            snprintf(line, sizeof(line), "APS %u CH %u", (unsigned int)wifi.ap_count, (unsigned int)wifi.unique_channels);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 64, line, fg, bg, scale_dashboard);
            snprintf(line, sizeof(line), "RSSI %d/%d", wifi.strongest_rssi, wifi.avg_rssi);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 88, line, fg, bg, scale_dashboard);

            snprintf(line, sizeof(line), "BT LOAD %d%%", bt.load_percent);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 128, line, accent, bg, scale_dashboard);
            snprintf(line, sizeof(line), "ADV %u DEV %u", (unsigned int)bt.adv_per_sec, (unsigned int)bt.unique_devices);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 152, line, fg, bg, scale_dashboard);
            snprintf(line, sizeof(line), "STATE %s", bt.state[0] ? bt.state : "INIT");
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 176, line, fg, bg, scale_dashboard);
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 212, "TOUCH FOR LIST", dim, bg, 1);
        } else {
            size_t list_page = view_page - 1;
            size_t start = list_page * LIST_LINES_PER_PAGE;
            size_t end = start + LIST_LINES_PER_PAGE;
            size_t row = 0;
            size_t idx;

            if (end > total_entries) {
                end = total_entries;
            }

            draw_text_scaled(SAFE_X + 2, SAFE_Y + 4, "DEVICE LIST", accent, bg, 2);
            snprintf(line, sizeof(line), "PAGE %u/%u TOUCH NEXT",
                     (unsigned int)view_page, (unsigned int)(total_pages - 1));
            draw_text_scaled(SAFE_X + 2, SAFE_Y + 30, line, dim, bg, 1);

            if (total_entries == 0) {
                draw_text_scaled(SAFE_X + 2, SAFE_Y + 64, "NO DEVICES YET", fg, bg, 1);
            } else {
                for (idx = start; idx < end; ++idx, ++row) {
                    int y = SAFE_Y + 52 + (int)row * 18;
                    if (idx < wifi_client_count) {
                        const wifi_client_t *client = &wifi_client_list[idx];
                        const char *vendor = wifi_vendor_name(client->mac);
                        snprintf(line, sizeof(line), "C %3d %s-%02X%02X",
                                 client->rssi, vendor, client->mac[1], client->mac[0]);
                    } else if (idx < wifi_client_count + bt_count) {
                        size_t bt_idx = idx - wifi_client_count;
                        snprintf(line, sizeof(line), "B %3d %s", bt_list[bt_idx].rssi, bt_list[bt_idx].name);
                    } else {
                        size_t ap_idx = idx - wifi_client_count - bt_count;
                        snprintf(line, sizeof(line), "A %3d %s", wifi_list[ap_idx].rssi, wifi_list[ap_idx].name);
                    }
                    draw_text_scaled(SAFE_X + 2, y, line, fg, bg, 1);
                }
            }
        }

        flush_screen();
        ESP_LOGI(TAG, "WIFI24=%d%% AP=%u WCLI=%u UNI_CH=%u RSSI_S=%d RSSI_A=%d | BT=%d%% ADV_S=%u UNI=%u STATE=%s",
                 wifi.load_percent,
                 (unsigned int)wifi.ap_count,
                 (unsigned int)wifi_client_count,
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
    memset(s_wifi_devices, 0, sizeof(s_wifi_devices));
    memset(s_wifi_clients, 0, sizeof(s_wifi_clients));
    memset(s_bt_devices, 0, sizeof(s_bt_devices));
    s_wifi_device_count = 0;
    s_wifi_client_count = 0;
    s_bt_device_count = 0;
    s_view_page = 0;
    s_wifi_client_seen_counter = 0;
    s_bt_seen_counter = 0;
    strncpy(s_bt_stats.state, "INIT", sizeof(s_bt_stats.state) - 1);

    bsp_display_init(&s_io_handle, &s_panel_handle, LCD_W * LCD_H * sizeof(uint16_t));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel_handle, 34, 0));
    bsp_display_brightness_init();
    bsp_display_set_brightness(100);

    ESP_ERROR_CHECK(wifi_monitor_init());
    ESP_ERROR_CHECK(bt_monitor_init());
    err = touch_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "touch init failed, continuing without touch");
    }

    xTaskCreate(wifi_scan_task, "wifi_scan_task", 8192, NULL, 5, NULL);
    xTaskCreate(bt_metrics_task, "bt_metrics_task", 4096, NULL, 5, NULL);
    if (s_touch_ready) {
        xTaskCreate(touch_task, "touch_task", 4096, NULL, 6, NULL);
    }
    xTaskCreate(display_task, "display_task", 12288, NULL, 4, NULL);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}
