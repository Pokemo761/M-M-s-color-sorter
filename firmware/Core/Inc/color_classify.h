/* color_classify.h - nearest-color classifier for the TCS34725 readings.
 * Uses the ratios R/C, G/C, B/C (brightness C is NOT used, it varies from candy to candy).
 * Centroids come from the Nov 28 hand test at FEED_US_MEAS ~2360 us.
 * Usage:  color_t col = color_classify(c, r, g, b);
 */
#ifndef COLOR_CLASSIFY_H
#define COLOR_CLASSIFY_H

#include <stdint.h>

typedef enum {
    COL_RED = 0, COL_ORANGE, COL_YELLOW, COL_GREEN, COL_BLUE, COL_BROWN,
    COL_EMPTY,      /* nothing in the pocket */
    COL_UNKNOWN     /* too far from every known color */
} color_t;

typedef struct { float r, g, b; } col_ref_t;

/* order must match the enum above (0..6) */
static const col_ref_t COL_REF[7] = {
    { 0.254f, 0.372f, 0.345f },   /* red    (3 samples)           */
    { 0.291f, 0.360f, 0.324f },   /* orange                       */
    { 0.276f, 0.389f, 0.310f },   /* yellow (3 samples)           */
    { 0.225f, 0.406f, 0.343f },   /* green                        */
    { 0.206f, 0.384f, 0.385f },   /* blue                         */
    { 0.230f, 0.383f, 0.354f },   /* brown                        */
    { 0.245f, 0.382f, 0.354f },   /* empty pocket (measure again at the final position) */
};

#define COL_MAX_DIST2  (0.040f * 0.040f)   /* reject if farther than this (squared) */
#define COL_MIN_C      150                 /* below this the reading is not valid  */

static inline color_t color_classify(uint16_t c, uint16_t r, uint16_t g, uint16_t b)
{
    if (c < COL_MIN_C) return COL_UNKNOWN;
    float fr = (float)r / c, fg = (float)g / c, fb = (float)b / c;
    float best = 1e9f;
    color_t bi = COL_UNKNOWN;
    for (int i = 0; i < 7; i++) {
        float dr = fr - COL_REF[i].r, dg = fg - COL_REF[i].g, db = fb - COL_REF[i].b;
        float d = dr * dr + dg * dg + db * db;
        if (d < best) { best = d; bi = (color_t)i; }
    }
    return (best > COL_MAX_DIST2) ? COL_UNKNOWN : bi;
}

#endif
