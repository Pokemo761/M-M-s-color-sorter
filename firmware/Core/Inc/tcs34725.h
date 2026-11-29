#ifndef TCS34725_H
#define TCS34725_H
#include "stm32l4xx_hal.h"
#include <stdint.h>

typedef struct { uint16_t c, r, g, b; } tcs_rgbc_t;

HAL_StatusTypeDef tcs_init(I2C_HandleTypeDef *hi2c, uint8_t *id_out);
HAL_StatusTypeDef tcs_data_ready(uint8_t *ready);
HAL_StatusTypeDef tcs_read(tcs_rgbc_t *out);
void tcs_led(uint8_t on);

#endif
