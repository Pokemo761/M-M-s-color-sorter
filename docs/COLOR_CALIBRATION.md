# Color calibration

The classifier does not use absolute brightness. It compares three ratios, **R/C, G/C and B/C**, with a reference value for each
of the six colors and the empty pocket, and picks the nearest. Brightness (C) varies a lot between individual candies (in my
machine green went from C=411 to 481) while the ratios stay within about 0.003 of each other.

The reference values depend on **your** machine: filament color, sensor-to-candy distance, LED, hood, ambient light leaks and
sensor gain. Redo them whenever you change any of these.

## Steps

1. Print/assemble the machine with a dark hood (see the README: black parts or blackened surfaces).
2. Flash the firmware with `SENSOR_TEST 1`. Park the feeder under the sensor (with `CAL_FEED 1`: press `]` in the serial
   terminal), or let the sorter run.
3. For each color, take **3 different candies**, one after another, and copy 2–3 stable `MEAS` lines per candy.
4. Take one reading with an **empty pocket**.
5. Save them as `data/color_samples/<color>.txt` with the names `red`, `orange`, `yellow`, `green`, `blue`, `brown`, `empty`.
6. Run:
   ```
   python tools/make_color_table.py data/color_samples
   ```
7. Paste the printed `COL_REF[7]` block into `firmware/Core/Inc/color_classify.h`. Keep the order (red, orange, yellow,
   green, blue, brown, empty): it matches the `color_t` enum.
8. In `main.c`, set `CUP_OF[]` to your chute cup order (index = color, value = cup).

## Reading the script's output

- **Distance between centres:** about 0.03 or more between two colors is comfortable. In my machine the closest pairs were
  brown/empty (0.015), red/empty (0.016), brown/green (0.026) and red/brown (0.027). Those are the ones to check first
  if you see mistakes.
- **TOO CLOSE:** two colors are not reliably separable. Darken the pocket and hood, reduce the sensor distance, or
  take more samples.
- **Samples vary:** one candy does not match the other two of the same color. Re-measure with the candy centered under the
  sensor hole.

## Tuning knobs in `color_classify.h`

- `COL_MAX_DIST2`: a reading farther than this from every color is reported as unknown (the chute stays where it is).
- `COL_MIN_C`: readings below this brightness are rejected as invalid.

## Example data

`data/color_samples/` contains the readings that produced the shipped table.
