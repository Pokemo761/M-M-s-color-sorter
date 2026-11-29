/* sorter.c -- non-blocking finite-state machine for the M&M's Minis sorter.
 *
 *  IDLE -> LOAD (agitate) -> SETTLE (move to MEASURE + settle) -> MEASURE -> CLASSIFY
 *       -> POSITION_CHUTE -> RELEASE -> RESET -> LOAD ...
 *  EMPTY pocket  : straight back to LOAD (no release needed), counted -> ERROR after N
 *  JAM (rotor seen in window): RESET + retry, counted -> ERROR after N
 *  The chute always reaches its target BEFORE the feeder opens (RELEASE).
 */
#include "sorter.h"
#include "servo.h"
#include "sorter_config.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>

static UART_HandleTypeDef *s_uart;
static sorter_state_t st = ST_IDLE;
static uint8_t running = 0;
static uint32_t t_enter;
static uint8_t sub;                 /* sub-step counter inside a state */
static uint8_t empty_cnt, jam_cnt;
static uint32_t stats[COL_N];
static const char *err_msg = "";
static uint16_t chute_us[CHUTE_POSITIONS] = CHUTE_US_INIT;
static uint16_t man_us = FEED_US_LOAD;
static uint16_t chute_man = 1500;

/* measurement accumulator */
static uint32_t acc_c, acc_r, acc_g, acc_b;
static uint8_t n_acc, discard;
static tcs_rgbc_t last;
static color_t result;

/* ---- colour model: feature = (r/sum, g/sum, b/sum, W_L * C/65535) -------- */
#define W_L 0.5f
typedef struct { float r, g, b, l; uint8_t valid; } centroid_t;
/* CAL: placeholders -- teach with keys 0..5 (see README) and paste the printed table here */
static centroid_t cen[6] = {
    { 0.55f, 0.22f, 0.23f, 0.05f, 1 },   /* RED    */
    { 0.25f, 0.48f, 0.27f, 0.05f, 1 },   /* GREEN  */
    { 0.18f, 0.32f, 0.50f, 0.04f, 1 },   /* BLUE   */
    { 0.42f, 0.40f, 0.18f, 0.12f, 1 },   /* YELLOW */
    { 0.52f, 0.30f, 0.18f, 0.08f, 1 },   /* ORANGE */
    { 0.42f, 0.33f, 0.25f, 0.01f, 1 },   /* BROWN  (bench Nov 27: dark, R-leaning) */
};
static uint16_t clear_empty_max = CLEAR_EMPTY_MAX;
static uint16_t clear_rotor_min = CLEAR_ROTOR_MIN;
static const char *NAMES[COL_N] = { "RED", "GREEN", "BLUE", "YELLOW", "ORANGE", "BROWN", "UNKNOWN", "EMPTY", "JAM" };
static const char *SNAMES[] = { "IDLE", "LOAD", "SETTLE", "MEASURE", "CLASSIFY", "POSITION_CHUTE",
                                "RELEASE", "RESET", "ERROR" };

/* ------------------------------------------------------------------ utils */
static void logf_(const char *fmt, ...)
{
    char buf[160];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) HAL_UART_Transmit(s_uart, (uint8_t *)buf, (uint16_t)(n < (int)sizeof buf ? n : (int)sizeof buf - 1), 50);
}

static void go(sorter_state_t s)
{
    st = s; t_enter = HAL_GetTick(); sub = 0;
}

static uint32_t in_state(void) { return HAL_GetTick() - t_enter; }

static void features(const tcs_rgbc_t *m, float f[4])
{
    float sum = (float)m->r + (float)m->g + (float)m->b;
    if (sum < 1.0f) sum = 1.0f;
    f[0] = m->r / sum; f[1] = m->g / sum; f[2] = m->b / sum;
    f[3] = W_L * (float)m->c / 65535.0f;
}

static color_t classify(const tcs_rgbc_t *m, float *best_d)
{
    if (m->c <= clear_empty_max) return COL_EMPTY;
    if (m->c >= clear_rotor_min) return COL_JAM;
    float f[4]; features(m, f);
    color_t best = COL_UNKNOWN; float bd = 1e9f;
    for (int i = 0; i < 6; i++) {
        if (!cen[i].valid) continue;
        float dr = f[0] - cen[i].r, dg = f[1] - cen[i].g, db = f[2] - cen[i].b, dl = f[3] - cen[i].l;
        float dd = sqrtf(dr * dr + dg * dg + db * db + dl * dl);
        if (dd < bd) { bd = dd; best = (color_t)i; }
    }
    if (best_d) *best_d = bd;
    return (bd <= COLOR_MAX_DIST) ? best : COL_UNKNOWN;
}

static void fault(const char *why)
{
    err_msg = why;
    servo_set(SERVO_FEED, FEED_US_LOAD);   /* pocket under the inlet = safe, nothing trapped */
    tcs_led(0);
    running = 0;
    go(ST_ERROR);
    logf_("ERROR: %s  (send 'e' to clear)\r\n", why);
}

static void print_help(void)
{
    logf_("\r\nCommands: s=start p=pause e=clear-error x=servos-limp h=help\r\n"
          " l/m/r = feeder to LOAD/MEAS/REL   +/- = nudge feeder 10 us   [/] = nudge chute 10 us\r\n"
          " c = read sensor   0..5 = teach R,G,B,Y,O,Brown from candy in window\r\n"
          " z = teach EMPTY (empty pocket in window)   w = teach JAM (rotor in window)\r\n"
          " k = print calibration table   t = statistics\r\n");
}

/* ------------------------------------------------------------------- API */
void sorter_init(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim)
{
    s_uart = huart;
    servo_init(htim);                       /* feeder starts at LOAD pulse, chute at 1500 us */
    tcs_led(0);
    uint8_t id = 0;
    if (tcs_init(hi2c, &id) != HAL_OK) {
        logf_("TCS34725 not found (ID=0x%02X). Check 3V3/GND/SDA=PB9/SCL=PB8 and pull-ups.\r\n", id);
        fault("sensor init");
        return;
    }
    logf_("\r\nM&M Minis sorter  -  TCS34725 ID 0x%02X OK\r\n", id);
    print_help();
    go(ST_IDLE);
}

void sorter_tick_10ms(void) { servo_update(); }

void sorter_command(char c)
{
    tcs_rgbc_t m; float f[4];
    switch (c) {
    case 's': if (st == ST_IDLE) { running = 1; empty_cnt = jam_cnt = 0; tcs_led(1); go(ST_LOAD); logf_("RUN\r\n"); } break;
    case 'p': running = 0; logf_("PAUSE requested (finishes current candy)\r\n"); break;
    case 'e': if (st == ST_ERROR) { empty_cnt = jam_cnt = 0; go(ST_IDLE); logf_("cleared\r\n"); } break;
    case 'x': running = 0; servo_disable(); go(ST_IDLE); logf_("servos limp - power-cycle or 'l' to re-arm\r\n"); break;
    case 'h': print_help(); break;
    case 'l': man_us = FEED_US_LOAD; servo_set(SERVO_FEED, man_us); break;
    case 'm': man_us = FEED_US_MEAS; servo_set(SERVO_FEED, man_us); break;
    case 'r': man_us = FEED_US_REL;  servo_set(SERVO_FEED, man_us); break;
    case '+': man_us += 10; servo_set(SERVO_FEED, man_us); logf_("feeder %u us\r\n", man_us); break;
    case '-': man_us -= 10; servo_set(SERVO_FEED, man_us); logf_("feeder %u us\r\n", man_us); break;
    case ']': chute_man += 10; servo_set(SERVO_CHUTE, chute_man); logf_("chute %u us\r\n", chute_man); break;
    case '[': chute_man -= 10; servo_set(SERVO_CHUTE, chute_man); logf_("chute %u us\r\n", chute_man); break;
    case 'c': case '0': case '1': case '2': case '3': case '4': case '5': case 'z': case 'w':
        if (st != ST_IDLE) { logf_("pause first\r\n"); break; }
        tcs_led(1); HAL_Delay(120);         /* manual/teach path only: blocking is fine here */
        if (tcs_read(&m) != HAL_OK) { logf_("I2C read failed\r\n"); break; }
        features(&m, f);
        logf_("C=%5u R=%5u G=%5u B=%5u  r=%.3f g=%.3f b=%.3f L=%.3f -> %s\r\n",
              m.c, m.r, m.g, m.b, f[0], f[1], f[2], f[3], NAMES[classify(&m, NULL)]);
        if (c >= '0' && c <= '5') {
            centroid_t *k = &cen[c - '0'];
            k->r = f[0]; k->g = f[1]; k->b = f[2]; k->l = f[3]; k->valid = 1;
            logf_("taught %s\r\n", NAMES[c - '0']);
        } else if (c == 'z') { clear_empty_max = (uint16_t)(m.c * 2u + 20u); logf_("EMPTY if C <= %u\r\n", clear_empty_max); }
        else if (c == 'w') { clear_rotor_min = (uint16_t)(m.c * 0.7f); logf_("JAM if C >= %u\r\n", clear_rotor_min); }
        break;
    case 'k':
        logf_("static centroid_t cen[6] = {\r\n");
        for (int i = 0; i < 6; i++)
            logf_("    { %.3ff, %.3ff, %.3ff, %.3ff, 1 },   /* %s */\r\n", cen[i].r, cen[i].g, cen[i].b, cen[i].l, NAMES[i]);
        logf_("};  CLEAR_EMPTY_MAX %u  CLEAR_ROTOR_MIN %u\r\n", clear_empty_max, clear_rotor_min);
        break;
    case 't':
        for (int i = 0; i < COL_N; i++) logf_("%-8s %lu\r\n", NAMES[i], (unsigned long)stats[i]);
        break;
    default: break;
    }
}

void sorter_poll(void)
{
    uint8_t ready;
    switch (st) {
    case ST_IDLE:
        break;

    case ST_LOAD:   /* sub 0: go to LOAD; then alternate WIGGLE/LOAD to break bridges */
        if (sub == 0) { servo_set(SERVO_FEED, FEED_US_LOAD); sub = 1; t_enter = HAL_GetTick(); }
        else if (servo_arrived(SERVO_FEED) && in_state() > 80) {
            if (sub > 2 * FEED_WIGGLE_CYCLES) {
                servo_set(SERVO_FEED, FEED_US_MEAS);
#if STIR_ENABLE
                servo_set(SERVO_STIR, STIR_US_REST);      /* tine parks while measuring/releasing */
#endif
                go(ST_SETTLE);
            } else {
                servo_set(SERVO_FEED, (sub & 1) ? FEED_US_WIGGLE : FEED_US_LOAD);
#if STIR_ENABLE
                /* stirrer swings opposite ways on alternate wiggles -> breaks arches at the nozzle */
                servo_set(SERVO_STIR, (sub & 1) ? STIR_US_REST + STIR_US_SWING : STIR_US_REST - STIR_US_SWING);
#endif
                sub++; t_enter = HAL_GetTick();
            }
        }
        if (in_state() > 4000) fault("LOAD timeout");
        break;

    case ST_SETTLE:
        if (servo_arrived(SERVO_FEED) && in_state() > FEED_SETTLE_MS) {
            acc_c = acc_r = acc_g = acc_b = 0; n_acc = 0; discard = 1;
            go(ST_MEASURE);
        }
        if (in_state() > FEED_MOVE_MS + 1500) fault("SETTLE timeout");
        break;

    case ST_MEASURE:   /* poll AVALID; throw away the first (partly pre-arrival) integration */
        if (tcs_data_ready(&ready) != HAL_OK) { fault("I2C error"); break; }
        if (ready && tcs_read(&last) == HAL_OK) {
            if (discard) discard = 0;
            else { acc_c += last.c; acc_r += last.r; acc_g += last.g; acc_b += last.b; n_acc++; }
            if (n_acc >= TCS_SAMPLES) go(ST_CLASSIFY);
        }
        if (in_state() > 1000) fault("sensor timeout");
        break;

    case ST_CLASSIFY: {
        tcs_rgbc_t m = { (uint16_t)(acc_c / n_acc), (uint16_t)(acc_r / n_acc),
                         (uint16_t)(acc_g / n_acc), (uint16_t)(acc_b / n_acc) };
        float dist = 0;
        result = classify(&m, &dist);
        stats[result]++;
        logf_("C=%u R=%u G=%u B=%u d=%.3f -> %s\r\n", m.c, m.r, m.g, m.b, dist, NAMES[result]);
        if (result == COL_EMPTY) {
            jam_cnt = 0;
            if (++empty_cnt >= MAX_EMPTY_RETRIES) fault("hopper empty or bridged");
            else go(ST_LOAD);
        } else if (result == COL_JAM) {
            if (++jam_cnt >= MAX_JAM_RETRIES) fault("rotor jammed (did not reach MEASURE)");
            else go(ST_RESET);
        } else {
            empty_cnt = jam_cnt = 0;
            uint8_t idx = (result <= COL_BROWN) ? (uint8_t)result : 5u;    /* UNKNOWN -> brown bin */
            servo_set(SERVO_CHUTE, chute_us[idx]);
            go(ST_POSITION_CHUTE);
        }
        break;
    }

    case ST_POSITION_CHUTE:   /* chute MUST be in place before the feeder opens */
        if (servo_arrived(SERVO_CHUTE) && in_state() > 150) { servo_set(SERVO_FEED, FEED_US_REL); go(ST_RELEASE); }
        if (in_state() > CHUTE_MOVE_MS + 1500) fault("chute timeout");
        break;

    case ST_RELEASE:
        if (servo_arrived(SERVO_FEED) && in_state() > 200) go(ST_RESET);
        break;

    case ST_RESET:
        servo_set(SERVO_FEED, FEED_US_LOAD);
        if (!running) { tcs_led(0); go(ST_IDLE); logf_("paused\r\n"); }
        else go(ST_LOAD);
        break;

    case ST_ERROR:
    default:
        break;
    }
    (void)SNAMES;
}
