/* tcs34725.c -- minimal HAL driver for the CQRobot TCS34725FN board (I2C, 0x29).
 * Register map: ams TCS3472 datasheet. Command byte = 0x80 | reg, +0x20 for auto-increment.
 */
#include "tcs34725.h"
#include "sorter_config.h"

#define CMD        0x80u
#define AUTOINC    0x20u
#define REG_ENABLE 0x00u
#define REG_ATIME  0x01u
#define REG_CONTROL 0x0Fu
#define REG_ID     0x12u
#define REG_STATUS 0x13u
#define REG_CDATAL 0x14u
#define EN_PON     0x01u
#define EN_AEN     0x02u
#define ADDR       (TCS_I2C_ADDR_7BIT << 1)   /* HAL wants the 8-bit form: 0x52 */
#define TMO        10u

static I2C_HandleTypeDef *s_i2c;

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t v)
{
    return HAL_I2C_Mem_Write(s_i2c, ADDR, CMD | reg, I2C_MEMADD_SIZE_8BIT, &v, 1, TMO);
}

static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Read(s_i2c, ADDR, CMD | AUTOINC | reg, I2C_MEMADD_SIZE_8BIT, buf, n, TMO);
}

HAL_StatusTypeDef tcs_init(I2C_HandleTypeDef *hi2c, uint8_t *id_out)
{
    s_i2c = hi2c;
    uint8_t id = 0;
    if (HAL_I2C_IsDeviceReady(s_i2c, ADDR, 3, TMO) != HAL_OK) return HAL_ERROR;
    if (rd(REG_ID, &id, 1) != HAL_OK) return HAL_ERROR;
    if (id_out) *id_out = id;
    if (id != 0x44 && id != 0x4D) return HAL_ERROR;      /* 0x44 = TCS34725, 0x4D = TCS34727 */
    if (wr(REG_ATIME, TCS_ATIME) != HAL_OK) return HAL_ERROR;
    if (wr(REG_CONTROL, TCS_GAIN) != HAL_OK) return HAL_ERROR;
    if (wr(REG_ENABLE, EN_PON) != HAL_OK) return HAL_ERROR;
    HAL_Delay(3);                                         /* 2.4 ms warm-up after PON (once, at boot) */
    return wr(REG_ENABLE, EN_PON | EN_AEN);
}

HAL_StatusTypeDef tcs_data_ready(uint8_t *ready)
{
    uint8_t st = 0;
    HAL_StatusTypeDef r = rd(REG_STATUS, &st, 1);
    *ready = (st & 0x01u) ? 1u : 0u;                      /* AVALID */
    return r;
}

HAL_StatusTypeDef tcs_read(tcs_rgbc_t *out)
{
    uint8_t b[8];
    HAL_StatusTypeDef r = rd(REG_CDATAL, b, 8);
    if (r != HAL_OK) return r;
    out->c = (uint16_t)(b[0] | (b[1] << 8));
    out->r = (uint16_t)(b[2] | (b[3] << 8));
    out->g = (uint16_t)(b[4] | (b[5] << 8));
    out->b = (uint16_t)(b[6] | (b[7] << 8));
    return HAL_OK;
}

void tcs_led(uint8_t on)
{
    GPIO_PinState s = (on ^ (LED_ACTIVE_HIGH ? 0u : 1u)) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, s);
}
