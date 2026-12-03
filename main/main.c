/* Sistema Linear de Transporte – maquina de estados, garra (servo), UART open-drain. */
#include <string.h>
#include <stdlib.h>
#include "config.h"
#include "motion.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "hal/gpio_ll.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "linear";

typedef enum { ST_ENERG = 0, ST_HOMING, ST_ESPERA, ST_COLETA, ST_FECHAR, ST_ENTREGA, ST_ABRIR, ST_RETORNO, ST_FALHA } state_t;
enum { CMD_STATUS = 0x01, CMD_PEGAR = 0x10, CMD_SOLTAR = 0x11, CMD_HOME = 0x12, CMD_REARME = 0x13, CMD_PARAR = 0x1F, CMD_NACK = 0xFF };
typedef struct { uint8_t cmd; int a, b; } cmd_t;

static volatile state_t g_state = ST_ENERG;
static volatile TickType_t g_last_rx;
static QueueHandle_t q_cmd;
static int servo_cur = SERVO_OPEN_US;

/* ---------------- Servo (LEDC 50 Hz, 14 bits) ---------------- */
static void servo_init(void)
{
    ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
                              .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = { .gpio_num = PIN_SERVO, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
                                .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0 };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}
static void servo_us(int us)
{
    uint32_t duty = (uint32_t)us * 16384 / 20000;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
static void servo_goto(int us)                           /* movimento gradual: nao bate no frasco */
{
    while (servo_cur != us) {
        int d = us - servo_cur;
        if (abs(d) > SERVO_STEP_US) d = (d > 0) ? SERVO_STEP_US : -SERVO_STEP_US;
        servo_cur += d; servo_us(servo_cur);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------- ID por resistor (apenas leitura/log) ---------------- */
static int read_id_raw(void)
{
    adc_oneshot_unit_handle_t h;
    adc_oneshot_unit_init_cfg_t u = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &h));
    adc_oneshot_chan_cfg_t c = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(h, ADC_CHANNEL_0, &c));   /* GPIO36 = ADC1_CH0 */
    long s = 0; int raw = 0;
    for (int i = 0; i < 32; i++) { adc_oneshot_read(h, ADC_CHANNEL_0, &raw); s += raw; }
    adc_oneshot_del_unit(h);
    return (int)(s / 32);
}

/* ---------------- UART open-drain (polling pelo mestre) ---------------- */
#define UARTN UART_NUM_2
static uint8_t crc8(const uint8_t *d, int n)
{
    uint8_t c = 0;
    for (int i = 0; i < n; i++) { c ^= d[i]; for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1); }
    return c;
}
static void send_frame(uint8_t dst, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t b[24]; int n = 0;
    b[n++] = 0xAA; b[n++] = dst; b[n++] = MY_ADDR; b[n++] = cmd; b[n++] = len;
    if (len) { memcpy(b + n, data, len); n += len; }
    b[n] = crc8(b + 1, n - 1); n++;
    uart_write_bytes(UARTN, b, n);
    uart_wait_tx_done(UARTN, pdMS_TO_TICKS(50));
    uart_flush_input(UARTN);                              /* descarta o eco dos proprios bytes */
}
static void uart_setup(void)
{
    uart_config_t cfg = { .baud_rate = UART_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                          .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    ESP_ERROR_CHECK(uart_driver_install(UARTN, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UARTN, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UARTN, PIN_UART_TX, PIN_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    gpio_ll_od_enable(&GPIO, PIN_UART_TX);               /* TX em dreno aberto (TX e RX na mesma linha) */
    gpio_set_pull_mode(PIN_UART_TX, GPIO_PULLUP_ONLY);   /* fraco; em producao: pull-up de 4,7 k no mestre */
    gpio_set_pull_mode(PIN_UART_RX, GPIO_PULLUP_ONLY);
}
static void reply_status(uint8_t dst)
{
    int32_t mm = motion_pos() / STEPS_PER_MM; if (mm < 0) mm = 0;
    uint8_t flags = (xTaskGetTickCount() - g_last_rx > pdMS_TO_TICKS(COMM_TIMEOUT_MS)) ? 1 : 0;
    uint8_t d[5] = { (uint8_t)g_state, (uint8_t)(mm >> 8), (uint8_t)mm, motion_fault(), flags };
    send_frame(dst, CMD_STATUS | 0x80, d, 5);
}
static void handle(uint8_t src, uint8_t cmd, const uint8_t *d, int len)
{
    g_last_rx = xTaskGetTickCount();
    cmd_t c = { .cmd = cmd, .a = X_COLETA_MM, .b = X_ENTREGA_MM };
    bool ok = false;
    switch (cmd) {
    case CMD_STATUS: reply_status(src); return;
    case CMD_PEGAR:
        if (len >= 4) { c.a = (d[0] << 8) | d[1]; c.b = (d[2] << 8) | d[3]; }
        ok = (g_state == ST_ESPERA) && c.a >= 0 && c.a <= X_MAX_MM && c.b >= 0 && c.b <= X_MAX_MM && xQueueSend(q_cmd, &c, 0) == pdTRUE;
        break;
    case CMD_SOLTAR: case CMD_HOME: ok = (g_state == ST_ESPERA) && xQueueSend(q_cmd, &c, 0) == pdTRUE; break;
    case CMD_REARME: ok = (g_state == ST_FALHA) && xQueueSend(q_cmd, &c, 0) == pdTRUE; break;
    case CMD_PARAR:  motion_abort(); ok = true; break;
    default: break;
    }
    if (ok) send_frame(src, cmd | 0x80, NULL, 0); else send_frame(src, CMD_NACK, &cmd, 1);
}
static void uart_task(void *arg)
{
    uint8_t buf[32]; int n = 0;
    for (;;) {
        int r = uart_read_bytes(UARTN, buf + n, sizeof(buf) - n, pdMS_TO_TICKS(20));
        if (r <= 0) { n = 0; continue; }                 /* silencio: descarta quadro incompleto */
        n += r;
        for (;;) {
            int i = 0; while (i < n && buf[i] != 0xAA) i++;
            if (i) { memmove(buf, buf + i, n - i); n -= i; }
            if (n < 6) break;
            int len = buf[4];
            if (len > 16) { memmove(buf, buf + 1, n - 1); n--; continue; }
            int tot = 6 + len;
            if (n < tot) break;
            if (crc8(buf + 1, tot - 2) == buf[tot - 1] && buf[1] == MY_ADDR) handle(buf[2], buf[3], buf + 5, len);
            memmove(buf, buf + tot, n - tot); n -= tot;
        }
    }
}

/* ---------------- Maquina de estados ---------------- */
static void set_state(state_t s) { g_state = s; ESP_LOGI(TAG, "estado -> %d", (int)s); }

static esp_err_t mv_mm(int mm)
{
    if (mm < 0 || mm > X_MAX_MM) return ESP_ERR_INVALID_ARG;
    int32_t tgt = mm * STEPS_PER_MM, dist = abs(tgt - motion_pos());
    uint32_t t = (uint32_t)(dist * 2000LL / V_CRUZ_SPS) + 2000;              /* 2x o tempo teorico + 2 s */
    return motion_move_to(tgt, V_CRUZ_SPS, ACC_SPS2, t);
}
static esp_err_t do_homing(void)
{
    esp_err_t e;
    motion_clear_fault(); motion_enable(true); vTaskDelay(pdMS_TO_TICKS(50));
    if (fc1_hit()) {                                      /* ja esta sobre a chave: afasta primeiro */
        motion_set_pos(0);
        if ((e = motion_move_to(BACKOFF_FAR_MM * STEPS_PER_MM, V_HOME_SPS, ACC_SPS2, 5000)) != ESP_OK) return e;
    }
    if ((e = motion_jog_home(V_HOME_SPS, (X_MAX_MM * 1000UL / (V_HOME_SPS / STEPS_PER_MM)) * 3 / 2 + 3000)) != ESP_OK) return e;
    motion_set_pos(0);
    if ((e = motion_move_to(BACKOFF_MM * STEPS_PER_MM, V_HOME_SPS, ACC_SPS2, 3000)) != ESP_OK) return e;
    if ((e = motion_jog_home(V_HOME_SLOW_SPS, 8000)) != ESP_OK) return e;
    motion_set_pos(0);                                    /* referencia final */
    return mv_mm(X_ESPERA_MM);
}
static void go_fault(void)
{
    motion_enable(false);                                 /* driver desabilitado */
    ESP_LOGE(TAG, "FALHA codigo %d", motion_fault());
    set_state(ST_FALHA);
}
static void sm_task(void *arg)
{
    cmd_t c; int x_col = X_COLETA_MM, x_ent = X_ENTREGA_MM;
    for (;;) {
        switch (g_state) {
        case ST_ENERG:  motion_enable(false); servo_us(SERVO_OPEN_US); vTaskDelay(pdMS_TO_TICKS(500)); set_state(ST_HOMING); break;
        case ST_HOMING:
            if (do_homing() == ESP_OK) set_state(ST_ESPERA);
            else { if (!motion_fault()) motion_set_fault(FAULT_HOME); go_fault(); }
            break;
        case ST_ESPERA:
            if (motion_fault()) { go_fault(); break; }      /* PARAR recebido em repouso */
            if (xQueueReceive(q_cmd, &c, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (c.cmd == CMD_PEGAR) { x_col = c.a; x_ent = c.b; set_state(ST_COLETA); }
                else if (c.cmd == CMD_SOLTAR) servo_goto(SERVO_OPEN_US);
                else if (c.cmd == CMD_HOME) set_state(ST_HOMING);
            }
            break;
        case ST_COLETA:  if (mv_mm(x_col) == ESP_OK) set_state(ST_FECHAR); else go_fault(); break;
        case ST_FECHAR:  servo_goto(SERVO_CLOSED_US); vTaskDelay(pdMS_TO_TICKS(GRIP_SETTLE_MS)); set_state(ST_ENTREGA); break;
        case ST_ENTREGA: if (mv_mm(x_ent) == ESP_OK) set_state(ST_ABRIR); else go_fault(); break;
        case ST_ABRIR:   servo_goto(SERVO_OPEN_US); vTaskDelay(pdMS_TO_TICKS(GRIP_SETTLE_MS)); set_state(ST_RETORNO); break;
        case ST_RETORNO: if (mv_mm(X_ESPERA_MM) == ESP_OK) set_state(ST_ESPERA); else go_fault(); break;
        case ST_FALHA:
            if (xQueueReceive(q_cmd, &c, pdMS_TO_TICKS(50)) == pdTRUE && c.cmd == CMD_REARME) { motion_clear_fault(); set_state(ST_HOMING); }
            break;
        }
    }
}

void app_main(void)
{
    q_cmd = xQueueCreate(4, sizeof(cmd_t));
    g_last_rx = xTaskGetTickCount();
    motion_init();
    servo_init(); servo_us(SERVO_OPEN_US);
    uart_setup();
    ESP_LOGI(TAG, "ID raw (GPIO%d) = %d  | endereco UART 0x%02X", PIN_ID, read_id_raw(), MY_ADDR);
    xTaskCreate(uart_task, "uart", 3072, NULL, 5, NULL);
    xTaskCreate(sm_task,   "sm",   4096, NULL, 4, NULL);
}
