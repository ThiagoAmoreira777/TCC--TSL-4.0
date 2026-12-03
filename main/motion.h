#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

enum { FAULT_NONE = 0, FAULT_FC1 = 1, FAULT_FC2 = 2, FAULT_TIMEOUT = 3, FAULT_STOP = 4, FAULT_HOME = 5 };

void     motion_init(void);
void     motion_enable(bool on);
void     motion_set_pos(int32_t steps);
int32_t  motion_pos(void);
bool     fc1_hit(void);
bool     fc2_hit(void);
uint8_t  motion_fault(void);
void     motion_clear_fault(void);
void     motion_set_fault(uint8_t f);
void     motion_abort(void);                         /* parada: marca FAULT_STOP */
esp_err_t motion_move_to(int32_t steps, uint32_t vmax_sps, uint32_t acc_sps2, uint32_t timeout_ms);
esp_err_t motion_jog_home(uint32_t v_sps, uint32_t timeout_ms); /* sentido negativo ate o FC1 */
