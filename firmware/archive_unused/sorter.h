#ifndef SORTER_H
#define SORTER_H
#include "stm32l4xx_hal.h"
#include "tcs34725.h"

typedef enum { COL_RED = 0, COL_GREEN, COL_BLUE, COL_YELLOW, COL_ORANGE, COL_BROWN, COL_UNKNOWN,
               COL_EMPTY, COL_JAM, COL_N } color_t;

typedef enum { ST_IDLE = 0, ST_LOAD, ST_SETTLE, ST_MEASURE, ST_CLASSIFY, ST_POSITION_CHUTE,
               ST_RELEASE, ST_RESET, ST_ERROR } sorter_state_t;

void sorter_init(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim);
void sorter_poll(void);          /* call from while(1); never blocks long */
void sorter_tick_10ms(void);     /* call from a 10 ms timebase (SysTick hook or loop) */
void sorter_command(char c);     /* single-char UART commands, see README */

#endif
