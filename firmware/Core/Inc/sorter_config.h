/* sorter_config.h -- every tunable number for the sorter firmware in one place.
 * Values marked CAL must be calibrated on YOUR machine (see README, "Calibration").
 */
#ifndef SORTER_CONFIG_H
#define SORTER_CONFIG_H

/* ---------------- Servo PWM (TIM3, 1 us tick, 20 ms period) --------------- */
#define SERVO_PULSE_MIN_US      500     /* hard clamp; never command outside this */
#define SERVO_PULSE_MAX_US      2500
#define SERVO_SLEW_US_PER_10MS  40      /* ~ 0.36 deg/ms -> gentle, avoids pinching */

/* Feeder station pulses (servo 1, PB4 / TIM3_CH1).            CAL          */
#define FEED_US_WIGGLE          (FEED_US_LOAD - 190)   /* ~17 deg below LOAD (bench-tuned Nov 27; never below LOAD-240) */
#define FEED_US_LOAD            1500   /* under the hopper hole (measured Nov 28) */
#define FEED_US_MEAS            2400   /* under the sensor hole (aimed Nov 28) */
#define FEED_US_REL             1030   /* over the chute drop hole (measured Nov 28) */
#define FEED_WIGGLE_CYCLES      5       /* bench-tuned Nov 27 */
#define FEED_MOVE_MS            450     /* time allowed to reach a station        */
#define FEED_SETTLE_MS          150     /* candy stops rocking before measuring   */

/* Hopper stirrer (servo 3, PB0 / TIM3_CH3) -- swings the dough-hook tine
 * +/- ~45 deg while the feeder wiggles at LOAD, parks at REST otherwise.   CAL     */
#define STIR_ENABLE             1
#define STIR_US_REST            1500    /* tine points to the wide (+X) side of the hopper */
#define STIR_US_SWING           500     /* +/- 500 us ~ +/- 45 deg. Do NOT exceed 550 (tine hits the wall) */

/* Chute positions (servo 2, PC7 / TIM3_CH2). Index = color_t.        CAL     */
#define CHUTE_POSITIONS         6
/* Bins 27 deg apart (~300 us on an SG90). Cup order = Red, Green, Blue, Yellow, Orange, Brown (see CUP_OF[] in main.c). 1500 us points between
 * bin 2 (blue) and bin 3 (yellow): press the chute on its horn pointing there at 1500 us. */
#define CHUTE_US_INIT { 1020, 1300, 1550, 1800, 1990, 2250 }   /* measured Nov 28, cup 0..5 */
#define CHUTE_MOVE_MS           400

/* ---------------- TCS34725 ------------------------------------------------- */
#define TCS_I2C_ADDR_7BIT       0x29
#define TCS_ATIME               0xEB    /* (256-0xEB)*2.4 ms = 50.4 ms integration */
#define TCS_GAIN                0x01    /* 0=1x 1=4x 2=16x 3=60x                   */
#define TCS_SAMPLES             3       /* averaged per candy                      */

/* LED control (orange wire). Polarity is NOT published by CQRobot:
 * run the bench test in README and set this accordingly.               CAL     */
#define LED_GPIO_PORT           GPIOA
#define LED_GPIO_PIN            GPIO_PIN_8      /* Arduino D7 */
#define LED_ACTIVE_HIGH         1

/* ---------------- Classification ------------------------------------------ */
#define CLEAR_EMPTY_MAX         0       /* CAL: C below this = empty pocket (black)  */
#define CLEAR_ROTOR_MIN         65535   /* CAL: C above this = white rotor in window = JAM */
#define COLOR_MAX_DIST          0.060f  /* CAL: chroma distance for "known" colour  */

/* ---------------- Fault handling ------------------------------------------ */
#define MAX_EMPTY_RETRIES       6       /* empty pockets in a row -> hopper empty / bridged */
#define MAX_JAM_RETRIES         3

#endif
