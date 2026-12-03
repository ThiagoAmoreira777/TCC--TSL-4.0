#pragma once
/* ===== Sistema Linear de Transporte – LOTTUS SIMA (ESP32 + ESP-IDF >= 5.2) =====
 * Ajuste os valores marcados com "AJUSTAR" na bancada. */

/* ---- Pinos (conforme o esquema/PCB) ---- */
#define PIN_STEP      13
#define PIN_DIR        4
#define PIN_ENA       27   /* ativo em nivel BAIXO; pull-up externo */
#define PIN_SERVO     18
#define PIN_FC1       39   /* home, contato NF: normal = 0, acionado/cabo rompido = 1 */
#define PIN_FC2       34   /* extremo, NF */
#define PIN_ID        36   /* ADC1_CH0 (divisor de identificacao) */
#define PIN_UART_RX   16
#define PIN_UART_TX   17

/* ---- Mecanica ---- */
#define STEPS_PER_MM  40   /* 200 passos * 1/8 / (2 mm * 20 dentes) */
#define DIR_POS_LEVEL  1   /* nivel de DIR que afasta o carro do home. AJUSTAR */

/* ---- Cotas em mm (AJUSTAR apos a montagem) ---- */
#define X_MAX_MM      300  /* curso util */
#define X_ESPERA_MM    10
#define X_COLETA_MM    20
#define X_ENTREGA_MM  150
#define BACKOFF_MM      2
#define BACKOFF_FAR_MM 20

/* ---- Movimento (AJUSTAR: comece baixo) ---- */
#define V_CRUZ_SPS   2000  /* 50 mm/s */
#define ACC_SPS2    10000  /* 250 mm/s^2 */
#define V_HOME_SPS    600  /* 15 mm/s */
#define V_HOME_SLOW_SPS 200 /* 5 mm/s */
#define VMIN_SPS      150

/* ---- Garra (largura de pulso do servo em us. AJUSTAR) ---- */
#define SERVO_OPEN_US   1200
#define SERVO_CLOSED_US 1700
#define SERVO_STEP_US     15  /* a cada 20 ms */
#define GRIP_SETTLE_MS   400

/* ---- Comunicacao ---- */
#define MY_ADDR       0x40
#define MASTER_ADDR   0x01
#define UART_BAUD    57600
#define COMM_TIMEOUT_MS 3000
