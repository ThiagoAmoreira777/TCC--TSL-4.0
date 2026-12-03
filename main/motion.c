/* Gerador de passos: ISR a 20 kHz, perfil trapezoidal em ponto fixo (sem float na ISR). */
#include <stdlib.h>
#include "motion.h"
#include "config.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "hal/gpio_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_attr.h"
#include "esp_log.h"

#define TICK_HZ 20000
#define Q       256                       /* velocidade em passos/s * 256 */
#define TH      ((int32_t)(TICK_HZ * Q))

typedef enum { M_IDLE = 0, M_MOVE, M_JOG } mmode_t;

static const char *TAG = "motion";
static volatile mmode_t mode = M_IDLE;
static volatile int32_t pos, target, v_q8, vmax_q8, vmin_q8, dv_q8, acc2, phase;
static volatile int8_t  dir = 1;
static volatile bool    step_hi;
static volatile uint8_t g_fault;
static SemaphoreHandle_t done_sem;

static inline __attribute__((always_inline)) void stop_isr(uint8_t fault, BaseType_t *hp)
{
    mode = M_IDLE; v_q8 = 0;
    if (fault) g_fault = fault;
    xSemaphoreGiveFromISR(done_sem, hp);
}

static bool IRAM_ATTR on_tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *u)
{
    BaseType_t hp = pdFALSE;
    if (step_hi) { gpio_ll_set_level(&GPIO, PIN_STEP, 0); step_hi = false; }   /* fim do pulso */
    if (mode == M_IDLE) return false;

    bool f1 = gpio_ll_get_level(&GPIO, PIN_FC1) != 0;
    bool f2 = gpio_ll_get_level(&GPIO, PIN_FC2) != 0;
    if (mode == M_JOG) {
        if (f1) { stop_isr(0, &hp); return hp == pdTRUE; }
    } else {
        if (dir < 0 && f1) { stop_isr(FAULT_FC1, &hp); return hp == pdTRUE; }
        if (dir > 0 && f2) { stop_isr(FAULT_FC2, &hp); return hp == pdTRUE; }
        int32_t rem = abs(target - pos);
        int32_t vs  = v_q8 / Q;                         /* passos/s */
        if ((rem - 1) * acc2 <= vs * vs) v_q8 -= dv_q8;  /* distancia de frenagem = v^2/(2a) */
        else if (v_q8 < vmax_q8) { v_q8 += dv_q8; if (v_q8 > vmax_q8) v_q8 = vmax_q8; }
        if (v_q8 < vmin_q8) v_q8 = vmin_q8;
    }
    phase += v_q8;
    if (phase >= TH) {
        phase -= TH;
        gpio_ll_set_level(&GPIO, PIN_STEP, 1); step_hi = true;
        pos += dir;
        if (mode == M_MOVE && pos == target) stop_isr(0, &hp);
    }
    return hp == pdTRUE;
}

static void set_dir(int8_t d)
{
    dir = d;
    gpio_set_level(PIN_DIR, (d > 0) ? DIR_POS_LEVEL : !DIR_POS_LEVEL);
}

void motion_init(void)
{
    gpio_set_level(PIN_ENA, 1);                          /* driver desabilitado */
    gpio_config_t out = { .pin_bit_mask = (1ULL << PIN_STEP) | (1ULL << PIN_DIR) | (1ULL << PIN_ENA),
                          .mode = GPIO_MODE_OUTPUT };
    gpio_config(&out);
    gpio_set_level(PIN_STEP, 0); gpio_set_level(PIN_DIR, 0); gpio_set_level(PIN_ENA, 1);
    gpio_config_t in = { .pin_bit_mask = (1ULL << PIN_FC1) | (1ULL << PIN_FC2), .mode = GPIO_MODE_INPUT };
    gpio_config(&in);                                    /* GPIO34/39: sem pull interno (pull-up externo) */

    done_sem = xSemaphoreCreateBinary();
    gptimer_handle_t tm;
    gptimer_config_t cfg = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000 };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &tm));
    gptimer_alarm_config_t al = { .alarm_count = 1000000 / TICK_HZ, .reload_count = 0, .flags.auto_reload_on_alarm = true };
    gptimer_event_callbacks_t cb = { .on_alarm = on_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(tm, &cb, NULL));
    ESP_ERROR_CHECK(gptimer_enable(tm));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(tm, &al));
    ESP_ERROR_CHECK(gptimer_start(tm));
    ESP_LOGI(TAG, "gerador de passos ativo a %d Hz", TICK_HZ);
}

void motion_enable(bool on)      { gpio_set_level(PIN_ENA, on ? 0 : 1); }
void motion_set_pos(int32_t s)   { pos = s; }
int32_t motion_pos(void)         { return pos; }
bool fc1_hit(void)               { return gpio_get_level(PIN_FC1) != 0; }
bool fc2_hit(void)               { return gpio_get_level(PIN_FC2) != 0; }
uint8_t motion_fault(void)       { return g_fault; }
void motion_clear_fault(void)    { g_fault = FAULT_NONE; }
void motion_set_fault(uint8_t f) { g_fault = f; }

void motion_abort(void)
{
    mode = M_IDLE; v_q8 = 0; g_fault = FAULT_STOP;
    xSemaphoreGive(done_sem);
}

static esp_err_t wait_done(uint32_t to_ms)
{
    if (xSemaphoreTake(done_sem, pdMS_TO_TICKS(to_ms)) != pdTRUE) {
        mode = M_IDLE; v_q8 = 0; g_fault = FAULT_TIMEOUT;
        return ESP_ERR_TIMEOUT;
    }
    return g_fault ? ESP_FAIL : ESP_OK;
}

esp_err_t motion_move_to(int32_t tgt, uint32_t vmax, uint32_t acc, uint32_t to_ms)
{
    if (g_fault) return ESP_FAIL;
    int32_t d = tgt - pos;
    if (d == 0) return ESP_OK;
    xSemaphoreTake(done_sem, 0);
    set_dir(d > 0 ? 1 : -1);
    target = tgt; vmax_q8 = (int32_t)(vmax * Q); vmin_q8 = VMIN_SPS * Q;
    acc2 = (int32_t)(2 * acc); dv_q8 = (int32_t)(acc * Q / TICK_HZ);
    v_q8 = vmin_q8; phase = 0;
    mode = M_MOVE;                                       /* por ultimo: libera a ISR */
    return wait_done(to_ms);
}

esp_err_t motion_jog_home(uint32_t v_sps, uint32_t to_ms)
{
    if (g_fault) return ESP_FAIL;
    xSemaphoreTake(done_sem, 0);
    set_dir(-1);
    v_q8 = (int32_t)(v_sps * Q); phase = 0;
    mode = M_JOG;
    return wait_done(to_ms);
}
