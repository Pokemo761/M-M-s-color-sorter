/* servo.c -- three SG90s on TIM3 CH1 (PB4, feeder), CH2 (PC7, chute), CH3 (PB0, hopper stirrer).
 * TIM3 must be configured for a 1 MHz tick and 20 000-count period (50 Hz),
 * so CCR value == pulse width in microseconds.
 */
#include "servo.h"
#include "sorter_config.h"

static TIM_HandleTypeDef *s_tim;
static uint16_t s_now[SERVO_COUNT]    = { FEED_US_LOAD, 1500, STIR_US_REST };
static uint16_t s_target[SERVO_COUNT] = { FEED_US_LOAD, 1500, STIR_US_REST };
static const uint32_t s_ch[SERVO_COUNT] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3 };

static uint16_t clamp(uint16_t us)
{
    if (us < SERVO_PULSE_MIN_US) return SERVO_PULSE_MIN_US;
    if (us > SERVO_PULSE_MAX_US) return SERVO_PULSE_MAX_US;
    return us;
}

static void apply(servo_id_t s)
{
    __HAL_TIM_SET_COMPARE(s_tim, s_ch[s], s_now[s]);
}

void servo_init(TIM_HandleTypeDef *htim)
{
    s_tim = htim;
    for (int i = 0; i < SERVO_COUNT; i++) {
        apply((servo_id_t)i);
        HAL_TIM_PWM_Start(s_tim, s_ch[i]);
    }
}

void servo_set(servo_id_t s, uint16_t us)  { s_target[s] = clamp(us); }
void servo_jump(servo_id_t s, uint16_t us) { s_target[s] = s_now[s] = clamp(us); apply(s); }
uint8_t servo_arrived(servo_id_t s)        { return s_now[s] == s_target[s]; }
uint16_t servo_now(servo_id_t s)           { return s_now[s]; }

void servo_update(void)
{
    for (int i = 0; i < SERVO_COUNT; i++) {
        int32_t err = (int32_t)s_target[i] - (int32_t)s_now[i];
        if (err == 0) continue;
        if (err >  SERVO_SLEW_US_PER_10MS) err =  SERVO_SLEW_US_PER_10MS;
        if (err < -SERVO_SLEW_US_PER_10MS) err = -SERVO_SLEW_US_PER_10MS;
        s_now[i] = (uint16_t)(s_now[i] + err);
        apply((servo_id_t)i);
    }
}

void servo_disable(void)
{
    for (int i = 0; i < SERVO_COUNT; i++) __HAL_TIM_SET_COMPARE(s_tim, s_ch[i], 0);
}
