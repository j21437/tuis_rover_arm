/*
 * RS04 CAN <-> USB シリアル ブリッジ (ESP32-S3 + SN65HVD230, ESP-IDF v5.x)
 *
 * ESP32-S3 は「CANフレームを中継するだけ」にして、RS04 のプロトコル処理は
 * すべて PC 側 (Python) で行う。プロトコルを変えてもESPを書き換えなくて済む。
 *
 * ---- シリアル行プロトコル (ASCII, 1行1メッセージ, 改行 '\n') ----
 * PC -> ESP
 *   T<ID 8桁hex><DLC 1桁><DATA hex>   拡張(29bit)フレーム送信  例: T0300FD7F80000000000000000
 *   t<ID 3桁hex><DLC 1桁><DATA hex>   標準(11bit)フレーム送信
 *   V                                  バージョン問い合わせ
 *   X                                  送信キューを破棄 (ACKが無く詰まった時など)
 *   Z                                  カウンタをリセット
 * ESP -> PC
 *   F<ID 8桁hex><DLC><DATA hex>        受信した拡張フレーム
 *   f<ID 3桁hex><DLC><DATA hex>        受信した標準フレーム
 *   S,<state>,<TEC>,<REC>,<txq>,<tx_failed>,<rx_missed>,<bus_err>,<arb_lost>,<enq_fail>,<rx_count>,<tx_count>
 *                                      CANステータス (200ms毎)
 *   V,rs04-bridge,<ver>                バージョン
 *   E,<内容>                           エラー/イベント
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/twai.h"
#include "esp_log.h"

/* ================= 設定 ================= */
#define CAN_TX_GPIO        GPIO_NUM_4   /* SN65HVD230 の TX(CTX) へ */
#define CAN_RX_GPIO        GPIO_NUM_5   /* SN65HVD230 の RX(CRX) へ */

/* PCとの接続方法
 *  1: USB Serial/JTAG (S3のネイティブUSB端子 "USB" に挿す)  ← 推奨
 *  0: UART0 (DevKitの "UART"/"COM" 端子 = USB-UART変換IC経由)
 *     ※0にする場合は menuconfig でコンソール出力を UART0 以外(USB/None)に変えること */
#define LINK_USB_SERIAL_JTAG 1
#define LINK_UART_NUM        UART_NUM_0
#define LINK_UART_BAUD       921600

#define STATUS_PERIOD_MS     200
#define FW_VERSION           "1.0"
/* ======================================== */

#if LINK_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#else
#include "driver/uart.h"
#endif

static SemaphoreHandle_t s_out_mtx;
static volatile uint32_t s_enq_fail = 0;  /* 送信キュー満杯で積めなかった数 */
static volatile uint32_t s_rx_count = 0;
static volatile uint32_t s_tx_count = 0;

static const char HEXCH[] = "0123456789ABCDEF";

/* ---------- PCリンク ---------- */
static void link_init(void)
{
#if LINK_USB_SERIAL_JTAG
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size = 4096;
    cfg.tx_buffer_size = 8192;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
#else
    const uart_config_t uc = {
        .baud_rate = LINK_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART_NUM, 4096, 8192, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART_NUM, &uc));
#endif
}

static int link_read(uint8_t *buf, size_t len, TickType_t to)
{
#if LINK_USB_SERIAL_JTAG
    return usb_serial_jtag_read_bytes(buf, len, to);
#else
    return uart_read_bytes(LINK_UART_NUM, buf, len, to);
#endif
}

static void link_write(const char *s, size_t len)
{
    xSemaphoreTake(s_out_mtx, portMAX_DELAY);
#if LINK_USB_SERIAL_JTAG
    /* PCが繋がっていない時に固まらないよう短いタイムアウト */
    usb_serial_jtag_write_bytes(s, len, pdMS_TO_TICKS(20));
#else
    uart_write_bytes(LINK_UART_NUM, s, len);
#endif
    xSemaphoreGive(s_out_mtx);
}

static void link_puts(const char *s) { link_write(s, strlen(s)); }

/* ---------- 16進ユーティリティ ---------- */
static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parse_hex(const char *s, int n, uint32_t *out)
{
    uint32_t v = 0;
    for (int i = 0; i < n; i++) {
        int h = hexv(s[i]);
        if (h < 0) return false;
        v = (v << 4) | (uint32_t)h;
    }
    *out = v;
    return true;
}

/* ---------- CAN受信 -> PC ---------- */
static void send_frame_line(const twai_message_t *m)
{
    char line[40];
    int n = 0;
    uint32_t id = m->identifier;
    if (m->extd) {
        line[n++] = 'F';
        for (int i = 7; i >= 0; i--) line[n++] = HEXCH[(id >> (i * 4)) & 0xF];
    } else {
        line[n++] = 'f';
        for (int i = 2; i >= 0; i--) line[n++] = HEXCH[(id >> (i * 4)) & 0xF];
    }
    uint8_t dlc = m->data_length_code > 8 ? 8 : m->data_length_code;
    line[n++] = (char)('0' + dlc);
    if (!m->rtr) {
        for (int i = 0; i < dlc; i++) {
            line[n++] = HEXCH[m->data[i] >> 4];
            line[n++] = HEXCH[m->data[i] & 0xF];
        }
    }
    line[n++] = '\n';
    link_write(line, n);
}

static void can_rx_task(void *arg)
{
    twai_message_t m;
    for (;;) {
        if (twai_receive(&m, portMAX_DELAY) == ESP_OK) {
            s_rx_count++;
            send_frame_line(&m);
        }
    }
}

/* ---------- PC -> CAN送信 ---------- */
static void report_bad(const char *s, int len)
{
    char e[48];
    int n = snprintf(e, sizeof e, "E,BAD_CMD,%.*s\n", len > 24 ? 24 : len, s);
    link_write(e, n);
}

static void handle_line(const char *s, int len)
{
    if (len <= 0) return;
    switch (s[0]) {
    case 'T':
    case 't': {
        const bool ext = (s[0] == 'T');
        const int idlen = ext ? 8 : 3;
        uint32_t id, b;
        if (len < 2 + idlen || !parse_hex(s + 1, idlen, &id)) { report_bad(s, len); return; }
        int dlc = s[1 + idlen] - '0';
        if (dlc < 0 || dlc > 8 || len < 2 + idlen + dlc * 2) { report_bad(s, len); return; }
        twai_message_t m;
        memset(&m, 0, sizeof m);
        m.identifier = ext ? (id & 0x1FFFFFFF) : (id & 0x7FF);
        m.extd = ext ? 1 : 0;
        m.data_length_code = (uint8_t)dlc;
        for (int i = 0; i < dlc; i++) {
            if (!parse_hex(s + 2 + idlen + i * 2, 2, &b)) { report_bad(s, len); return; }
            m.data[i] = (uint8_t)b;
        }
        if (twai_transmit(&m, pdMS_TO_TICKS(2)) == ESP_OK) s_tx_count++;
        else s_enq_fail++;
        return;
    }
    case 'V':
        link_puts("V,rs04-bridge," FW_VERSION "\n");
        return;
    case 'X':
        twai_clear_transmit_queue();
        return;
    case 'Z':
        s_enq_fail = 0; s_rx_count = 0; s_tx_count = 0;
        return;
    default:
        report_bad(s, len);
        return;
    }
}

static void link_rx_task(void *arg)
{
    static char line[64];
    int n = 0;
    bool overflow = false;
    uint8_t buf[128];
    for (;;) {
        int r = link_read(buf, sizeof buf, pdMS_TO_TICKS(50));
        for (int i = 0; i < r; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (n > 0 && !overflow) handle_line(line, n);
                n = 0;
                overflow = false;
            } else if (n < (int)sizeof(line) - 1) {
                line[n++] = c;
            } else {
                overflow = true;  /* 長すぎる行は捨てる */
            }
        }
    }
}

/* ---------- バスエラー監視 / 自動復帰 ---------- */
static void alert_task(void *arg)
{
    uint32_t a;
    for (;;) {
        if (twai_read_alerts(&a, portMAX_DELAY) != ESP_OK) continue;
        if (a & TWAI_ALERT_ERR_PASS)       link_puts("E,ERR_PASSIVE\n");
        if (a & TWAI_ALERT_ERR_ACTIVE)     link_puts("E,ERR_ACTIVE\n");
        if (a & TWAI_ALERT_RX_QUEUE_FULL)  link_puts("E,RX_QUEUE_FULL\n");
        if (a & TWAI_ALERT_BUS_OFF) {
            link_puts("E,BUS_OFF\n");
            twai_initiate_recovery();
        }
        if (a & TWAI_ALERT_BUS_RECOVERED) {
            twai_start();
            link_puts("E,BUS_RECOVERED\n");
        }
    }
}

static void status_task(void *arg)
{
    char line[160];
    twai_status_info_t st;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATUS_PERIOD_MS));
        if (twai_get_status_info(&st) != ESP_OK) continue;
        const char *ss = "?";
        switch (st.state) {
        case TWAI_STATE_STOPPED:    ss = "STOPPED"; break;
        case TWAI_STATE_RUNNING:    ss = "RUNNING"; break;
        case TWAI_STATE_BUS_OFF:    ss = "BUS_OFF"; break;
        case TWAI_STATE_RECOVERING: ss = "RECOVERING"; break;
        default: break;
        }
        int n = snprintf(line, sizeof line,
                         "S,%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
                         ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n",
                         ss, st.tx_error_counter, st.rx_error_counter, st.msgs_to_tx,
                         st.tx_failed_count, st.rx_missed_count, st.bus_error_count,
                         st.arb_lost_count, (uint32_t)s_enq_fail, (uint32_t)s_rx_count,
                         (uint32_t)s_tx_count);
        link_write(line, n);
    }
}

void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    s_out_mtx = xSemaphoreCreateMutex();
    link_init();

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
    g.tx_queue_len = 32;
    g.rx_queue_len = 128;
    g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_ERR_PASS |
                       TWAI_ALERT_ERR_ACTIVE | TWAI_ALERT_RX_QUEUE_FULL;
    twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();   /* RS04 の初期値は 1Mbps */
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&g, &t, &f));
    ESP_ERROR_CHECK(twai_start());

    xTaskCreatePinnedToCore(can_rx_task,  "can_rx",  4096, NULL, 12, NULL, 1);
    xTaskCreatePinnedToCore(link_rx_task, "link_rx", 4096, NULL, 11, NULL, 1);
    xTaskCreatePinnedToCore(alert_task,   "alert",   3072, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(status_task,  "status",  3072, NULL, 5,  NULL, 0);

    link_puts("V,rs04-bridge," FW_VERSION "\n");
}
