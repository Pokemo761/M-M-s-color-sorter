#ifndef SERVO_H
#define SERVO_H
#include "stm32l4xx_hal.h"
#include <stdint.h>

typedef enum { SERVO_FEED = 0, SERVO_CHUTE = 1, SERVO_STIR = 2, SERVO_COUNT } servo_id_t;

void     servo_init(TIM_HandleTypeDef *htim);         /* starts CH1+CH2+CH3, pulses at current targets */
void     servo_set(servo_id_t s, uint16_t us);       /* slewed move */
void     servo_jump(servo_id_t s, uint16_t us);      /* immediate move (use sparingly) */
uint8_t  servo_arrived(servo_id_t s);
uint16_t servo_now(servo_id_t s);
void     servo_update(void);                          /* call every 10 ms */
void     servo_disable(void);                         /* pulses off -> servos go limp */

#endif
