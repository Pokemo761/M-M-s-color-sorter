# M&M's Minis Color Sorter — Phase 1: Feeder Calibration Prototype

> **Update Nov 24, measured:** candy D = 10.0, T = 5.5 (gauge); horn fit tightened. Pocket 11.5, rotor 6.1 thick,
> inserts 11.0/11.5/12.0/12.5. Rotor comes in 3 horn fits (`05_feeder_rotor_1dot/2dot/3dot`) matching the recesses of
> `02b_horn_fit_coupon_v2.stl`.
> **Update Nov 25 (v4), measured sensor board:** sensor chip 3.44 mm from the bottom edge, side-entry 6-pin connector
> 6.37 mm tall on the component side. New carrier: board rests face-down on 2 edge rails, 12 mm optical bore + snout centred on
> the chip, connector space underneath, cable exits through the connector-end wall. Hood (in the cover) and cap enlarged and
> rotated 50 deg to fit. Sensor-to-candy distance now 13.3-23.3 mm (covers the 20 mm MFR recommendation). Test-fit part:
> `08a_sensor_fit_test.stl`. Changed: 07 cover, 08 carrier, 09 cap. 
> **Update Nov 24 (v3), measured servo:** ear-top → horn-top = 13.77 mm, horn 34.3 mm long → servo block lowered 1.77 mm (base changed), rotor horn recess lengthened.

Target hardware: STM32 NUCLEO-L476RG, CQRobot TCS34725FN (AngelTCS34725US), 2× SG90, 5 V 3 A adapter, 1000 µF/10 V cap, PLA on a Bambu Lab printer.

You asked me not to build the whole machine around guessed measurements, so this package does two things:

1. It lets you **measure what is still unknown**: the candy, the horn, and the sensor board.
2. It gives you a **working feeder + sensor module** that you test with real candy in Week 1.

When the fit is confirmed, the same module bolts into the full machine (Phase 2: chute, bins, frame, NUCLEO mount).

Everything comes from one parametric source (`cad/params.py`). Rebuilding after you measure takes one command and about 15 seconds:

```
cd cad
pip install cadquery trimesh manifold3d matplotlib
python build.py --candy-d 9.4 --candy-t 4.8 --horn-len 32.5 --tab-to-horn 11.8
python render.py          # optional: refresh drawings/
```

`build.py` re-exports every STL/STEP file and re-runs **99 automated checks** (`reports/validation_report.md`). The checks cover closed/manifold meshes, fit on a 180 mm bed, interference between parts at every servo station, candy clearance, and the kinematic and torque rules. With the default (estimated) inputs, all 99 pass.

---

## 1. Design review: what was missing or risky

| Item | Status | What I did |
|---|---|---|
| **M&M's Minis D × T** | **No reliable published value.** Marketing copy only says they are "3.6 mm smaller" than regular M&M's. | Defaults D = 9.5, T = 5.0 are **[EST]**. Print `01_candy_gauge.stl` first and measure the largest of 20 candies. |
| CQRobot board size, hole Ø, I²C address, distance | Published: 30.5 × 23 mm, Ø3.0 holes, 0x29, 20 mm recommended | Used as **[MFR]**. |
| CQRobot **hole spacing, optical centre, LED polarity** | **Not published** (I checked the product page, the CQRobot PDF, and wiki mirrors) | The mount doesn't depend on hole spacing: the board drops face-down into a pocket that fits its outline. Optical-centre offset is a parameter (`sens_oc_dx/dy`). LED polarity is a firmware `#define`, with a 1-minute bench test (§7). |
| SG90 ear height / horn size | Varies between clones | **[EST]**. Use `02_horn_fit_coupon.stl` plus calipers, then set `horn_len` and `servo_tab_to_horn_top`. The ear pilot holes are slotted ±0.8 mm. |
| **DC barrel-to-screw-terminal adapter** | **Not in your cart** | Needed to get 5 V off the adapter plug without cutting it. Check that it matches your plug (most 5 V/3 A adapters use 5.5 × 2.1 mm). |
| **Mini breadboard or terminal strip** | Not listed | Needed to split 5 V/GND between two servos, the capacitor, and the ground link to the NUCLEO. |
| Bearings / shafts | None owned, none needed | The rotor floats between the floor and the cover and is driven by the servo horn. There are no bearings. |
| Recommended 20 mm sensing distance vs a 9.5 mm candy | Conflict: at 20 mm the sensor's field of view is much wider than the candy | The adjustable range is **6.1–18.1 mm**. Start around 8–10 mm. If you really want 20 mm, set `carrier_travel = 15` and use M3×25 jack screws. |

**Biggest remaining risk: hopper bridging.** Lentil-shaped candy can arch over a 14 mm outlet. The design counters it in three ways: one hopper wall is vertical (asymmetric hoppers bridge less), the far wall is at 53°, and the firmware swings the rotor ±12° under the outlet twice per cycle. The "empty pocket" detector counts failures and stops the machine with "hopper empty or bridged" after 6 empties in a row. This is exactly what the Week-1 test is for.

---

## 2. Feeder concept: single-pocket rotary escapement

![motion](../drawings/feeder_motion_sequence.png)

Three stacked plates plus a floating rotor:

```
 z (mm)
 9.9 ┌──────── cover (4.0) ── inlet @L ── window @M ── solid @R ───────┐  + integral sensor hood
 5.9 ├──────── spacer ring (rotor + 0.3 gap) ──────────────────────────┤
 5.6 │   rotor (= pocket depth = T + 0.6), pocket insert at R30         │  slides on floor
 0.0 ├──────── floor / base (4.0) ── solid @L, @M ── discharge Ø15 @R ──┤
-4.0 └── servo block, SG90 ears at z = -9.8, spout below discharge ─────┘
```

| Station | Rotor angle | Cover above pocket | Floor below pocket | Result |
|---|---|---|---|---|
| **L** Load | 0° (agitate to −12°) | Inlet Ø12 with funnel | **Solid** | One candy drops in and rests on the floor |
| **M** Measure | 75° | Ø9.0 window (smaller than the candy) inside a light-tight hood | **Solid** | Candy sits still, supported, and shielded from light |
| **R** Release | 135° | **Solid** (hopper sealed) | Ø15 discharge hole | Candy drops into the spout or chute |

Why this answers the "a pocket in a disc isn't a chamber" concern:

- **The floor is stationary.** The pocket is a through-hole, so its "bottom" is the fixed base plate. The base is solid under L and M and open only at R. The candy can't fall early; the closest it gets to the discharge hole is 17 mm of solid floor at M.
- **The cover is stationary.** At M and R the cover is solid over the pocket, so no second candy can enter. The window is smaller than the candy, so the candy can't come out through it.
- **Exactly one candy.** Pocket Ø = D + 1.5 = 11.0, which is less than 2D, so two can't lie side by side. Depth = T + 0.6, so a flat candy sits completely below the rotor top and nothing sticks up to be sheared when the pocket leaves the inlet.
- **No crushing.** The inlet is countersunk (wider at the top), so a candy standing on edge or a second candy dipping in gets pushed **up** back into the hopper instead of being pinched. The servo slews at about 0.36°/ms. Worst-case force at the pocket is 5.9 N at stall.
- **Torque.** Estimated friction torque is about 1.5 mN·m against SG90 stall of about 177 mN·m: a margin of about 120×.
- **Servo travel.** 147° total (135° + 12° wiggle), within the SG90's ~180°. Release tolerates ±3.8° of position error.
- **Replaceable insert.** It is a top-hat sleeve held captive by its flange between rotor and floor. Four pocket sizes are provided (10.5 / 11.0 / 11.5 / 12.0 for D = 9.5).
- **Jam clearing.** Remove 4 screws and lift off the cover with the sensor still inside the hood. The rotor lifts out using its two lift holes.
- **Jam detection without a position sensor.** Print the rotor **white** and the base and inserts **black**. At M the sensor then sees black = empty pocket, white = rotor didn't arrive (jam), and colour = candy.

Dimensioned drawing: `drawings/feeder_dimensioned_drawing.pdf`. Section view: `drawings/feeder_section_measure.png`.

---

## 3. Files

| File | Qty | Colour | Notes |
|---|---|---|---|
| `01_candy_gauge.stl` | 1 | any | Holes 8.0–11.0 (diameter, candy lying flat), slots 4.0–7.0 (thickness, candy on edge). The dot count shows the column (1 dot = smallest). |
| `02_horn_fit_coupon.stl` | 1 | any | Left recess = tight (fit 0.2), right = loose (fit 0.4) |
| `03_feeder_base.stl` | 1 | **black** | Floor, servo block, discharge spout, nut traps |
| `04_feeder_spacer.stl` | 1 | any | Thickness = rotor + 0.3 |
| `05_feeder_rotor.stl` | 1 | **white** | |
| `06_pocket_insert_*.stl` | 1 each | **black** | Print all 4 and test |
| `07_feeder_cover.stl` | 1 | **black** | Includes the sensor hood |
| `08_sensor_carrier.stl` | 1 | **black** | Board drops in face-down |
| `09_sensor_cap.stl` | 1 | **black** | |
| `10_test_hopper.stl` | 1 | any | ~70 cm³ (≈50 g of candy) |
| `11_feeder_test_stand.stl` | 1 | any | 50 mm tall; a cup goes underneath |

`step/` holds a STEP file for every part plus `00_feeder_prototype_assembly.step`, which includes estimated SG90 and horn envelopes.

### Bambu Studio settings

PLA, 0.4 mm nozzle, 0.20 mm layers, 3 walls, 15–20 % gyroid infill (rotor and inserts: 4 walls, 30 %). **No supports for any part.** Every STL is already in print orientation.

- **Use the smooth PEI / Cool Plate if you have one.** The floor (base) and the rotor top are printed face-down and become the sliding surfaces.
- Set elephant-foot compensation to 0.15 mm, or the insert flanges will fit tight.
- Print order: **gauge + coupon first** (≈20 min) → measure → rebuild → base, spacer, rotor, inserts, cover → carrier, cap, hopper, stand.

---

## 4. Hardware BOM (from your kit)

| Part | Qty | Use |
|---|---|---|
| M3×16 socket cap + M3 nut | 4 | Cover + spacer + base stack (nuts sit in hex traps under the base) |
| M3×10 | 2 | Hopper flange → self-tapped into the spacer |
| M3×20 + M3 nut | 2 | Sensor jack screws (nuts sit in the carrier traps) |
| M3×12 | 4 | Stand → base bosses (self-tapping) |
| SG90 self-tapping screws (supplied with servo) | 2 + horn screw | Servo ears → base block; horn → spline |
| M2 washers | as needed | Shims under the servo ears if the horn rubs the rotor |
| 1000 µF/10 V, barrel adapter, breadboard | 1 each | Servo power |

Check your kit's M3 lengths. If it has no M3×16, use M3×20 (it will stick out about 4 mm below the base, which is fine on the stand).

---

## 5. Assembly

1. Press 4 M3 nuts into the hex traps under the base.
2. Run `l` in the firmware (or send 1500 µs) so the servo sits at a known position. Then fit the double-arm horn and its screw.
3. Push the servo up through the block until the ears touch it, cable end down. Screw in with the supplied screws.
4. Put the chosen insert into the rotor from below (flange down). Lower the rotor onto the horn with the pocket at roughly the L position. The horn arms engage the recess, and the rotor rests on the floor.
5. Add the spacer and the cover. Fit the 4× M3×16 screws.
6. Press 2 M3 nuts into the carrier. Lay the sensor **face-down** in the carrier with the cable leaving through the notch or upward. Lower it into the hood, put on the cap, and thread the M3×20 jack screws through the cap into the carrier nuts. Turn both screws equally to set the distance; each full turn = 0.5 mm.
7. Screw on the hopper (2× M3×10) and mount everything on the stand.
8. **Check the horn depth:** the rotor must spin freely by hand (with the servo unpowered). If it lifts or rubs, add M2 washers under the servo ears.

**Week-1 no-electronics test:** leave the servo out. Turn the rotor through the floor's centre hole with a finger in the horn recess, between L, M and R. Run 100 cycles with 30+ candies in the hopper, then fill in the table in §8.

---

## 6. Wiring

| From | To (NUCLEO-L476RG) | Notes |
|---|---|---|
| Sensor **red** VCC | **3V3** (CN6) | The board has an on-board level shifter and runs on 3.3 V |
| Sensor **black** GND | GND | |
| Sensor **green** SDA | **PB9** (Arduino D14) | I2C1_SDA, AF4 |
| Sensor **blue** SCL | **PB8** (Arduino D15) | I2C1_SCL, AF4 |
| Sensor **orange** LED | **PA8** (Arduino D7) | GPIO output; polarity per §7 |
| Sensor **yellow** INT | not connected | (optional: PA9 / D8, input, pull-up) |
| Servo 1 (feeder) signal | **PB4** (D5) | TIM3_CH1, AF2 |
| Servo 2 (chute) signal | **PC7** (D9) | TIM3_CH2, AF2 |
| Both servos red / brown | External **+5 V / GND** | Via the barrel adapter and breadboard |
| 1000 µF cap | Across external 5 V/GND, next to the servo connectors | **Stripe = negative.** 10 V rating ≥ 5 V. |
| External GND | One wire to NUCLEO GND | Common reference for the PWM signals |

**Never** connect the external 5 V to the NUCLEO 5V, E5V or VIN pins. The NUCLEO stays powered over USB only, so nothing back-feeds the ST-LINK USB rail.

Power-up order: USB first (PWM starts at the safe LOAD pulse), then the 5 V adapter. To shut down, send `p` and wait for "paused", then unplug 5 V, then USB.

Check the I²C pull-ups before the first power-up. With everything unpowered, measure resistance from SDA to VCC and from SCL to VCC on the sensor board. 2–10 kΩ means it has its own pull-ups (expected). If you read open circuit, enable the internal pull-ups on PB8/PB9 in CubeMX and keep I²C at 100 kHz.

---

## 7. Firmware (STM32CubeIDE + HAL, C)

`firmware/Core/` contains:

- `tcs34725.c/.h`: register-level HAL driver. Checks ID 0x44, sets ATIME/gain, polls AVALID, does an auto-increment read of all 8 bytes.
- `servo.c/.h`: TIM3 CH1/CH2 driver with slew limiting, done in a 10 ms tick.
- `sorter.c/.h`: the non-blocking FSM `IDLE → LOAD → SETTLE → MEASURE → CLASSIFY → POSITION_CHUTE → RELEASE → RESET`, plus `ERROR`. It handles empty/jam retries, rejects unknown colours to bin 6, keeps statistics, and has the UART teach mode.
- `sorter_config.h`: every tunable value.
- `main_user_code.c.txt`: the blocks to paste into the CubeMX-generated `main.c` USER CODE sections. **That is the only generated file you edit.**

All three `.c` files pass a `-Wall -Wextra` syntax check against HAL stubs. They have **not** been built against the real HAL or run on hardware yet; that is your first CubeIDE build.

### CubeMX setup

1. New project → Board Selector → **NUCLEO-L476RG** → "Initialize all peripherals with their default mode" = Yes. This gives you USART2 on the ST-LINK virtual COM port, the B1 button, and the LD2 LED.
2. Clock: SYSCLK 80 MHz (the default HSI→PLL setting); APB1 timer clock = 80 MHz.
3. **I2C1**: Standard mode, 100 kHz. **Move the pins:** click PB8 → I2C1_SCL and PB9 → I2C1_SDA (CubeMX defaults to PB6/PB7).
4. **TIM3**: Clock source internal. CH1 = PWM Generation CH1 on **PB4**, CH2 = PWM Generation CH2 on **PC7**. Prescaler **79**, Period **19999**, Pulse 1500, auto-reload preload Enable. That gives 1 µs ticks at 50 Hz.
5. **USART2**: 115200 8N1, NVIC "USART2 global interrupt" enabled.
6. **PA8**: GPIO_Output, push-pull, initial level Low.
7. Keep SYS → Debug = Serial Wire (PB4's JTAG function is then free).
8. Generate code. Copy `firmware/Core/Inc/*` and `Core/Src/*.c` into the project, then paste in the `main_user_code` blocks.
9. Project Properties → C/C++ Build → Settings → MCU Settings → tick **"Use float with printf from newlib-nano"**.

### Bring-up and calibration (UART terminal, 115200)

1. **LED polarity:** with the orange wire unconnected, see whether the LED is on. Then touch it to GND, then to 3V3. Set `LED_ACTIVE_HIGH` to match.
2. **Feeder stations:** send `l`, `m`, `r`, then fine-tune with `+`/`-` (10 µs steps). Write the pulses into `FEED_US_LOAD/MEAS/REL`. Starting values are roughly 800 / 1630 / 2300 µs at ≈10.5 µs per degree. If pulses need to go *down* from L to R on your servo, that's fine; just enter what you find.
3. **Thresholds:** with the empty pocket at M, send `z`. Turn the rotor off-station so the white rotor fills the window, then send `w`.
4. **Colours:** for each colour, place a candy at M and send `0` (red), `1` (green), `2` (blue), `3` (yellow) or `4` (orange). Repeat with a few candies per colour. Send `k` and paste the printed table into `sorter.c`.
5. Press the blue **USER** button or send `s` to run. `t` shows statistics. Brown and anything outside `COLOR_MAX_DIST` goes to the reject bin.

Suggested sensor starting point: ATIME 0xEB (50 ms), gain 4×, LED on, distance 8–10 mm. Raise the gain if C < 1000 on a yellow candy, lower it if any channel saturates.

---

## 8. Week-1 feeder acceptance test

Fill this in for each insert size, using 100 cycles with ≥30 candies in the hopper.

| Insert ID | Single fills | Empty | On-edge / stuck | Damaged | Notes |
|---|---|---|---|---|---|
| 10.5 | | | | | |
| 11.0 | | | | | |
| 11.5 | | | | | |
| 12.0 | | | | | |

**Pass criteria:** ≥ 95 % single fill within 2 wiggles, 0 damaged candies, 0 double feeds.

If it fails because of bridging, try in this order: (1) raise `FEED_WIGGLE_CYCLES` to 3–4, (2) `hopper_out` = 16 and rebuild, (3) tell me the result and I'll add a passive agitator finger to the rotor.

---

## 9. Phase 2 preview (after you confirm the fit)

These are preliminary dimensions only; they get refined from your measurements.

- **Overall envelope:** about 220 × 220 × 260 mm. The feeder module bolts into a frame at a floor height of ≈ z 130.
- **Chute:** 70 mm long, U-section, 30° slope, on Servo 2. The servo axis sits vertically **under the feeder spout**.
- **Bins:** 6 positions at 27° spacing (135° total) on a ≈R 85 arc: red, green, blue, yellow, orange, reject (brown/unknown). Each bin is about 36 mm wide.
- **Frame:** base_section_A/B (each ≤ 180 mm) plus two side towers.
- **Hopper:** 100 × 100 × 70 mm, keeping this outlet interface.
- **NUCLEO mount:** a raised, roofed tray with candy shielding, USB and reset access, and cable channels. Its hole coordinates will come from ST UM1724 and be verified against your board.
- **Schedule:** Week 1 = this package plus sensor/servo bring-up. Week 2 = chute, bins, frame and 3-colour sorting. Week 3 = 5 colours, accuracy runs, demo video, report.

## 10. Known open risks

1. Hopper bridging (see above).
2. All candy, horn and servo dimensions are estimates until you measure them.
3. The sensor's optical centre and LED layout are unknown. The carrier aperture (24 × 18 mm) assumes the sensor chip and LEDs sit near the board centre and that the board has no tall front-side components within 3 mm of its edges. Check your board.
4. Chocolate dust on the floor will drift the "empty" threshold. Re-teach `z` each session.
5. Red, orange and brown can be hard to tell apart under the white LED. Distance and the black background matter, so teach with real candies.
6. An SG90 jumps to the first commanded position at power-up. LOAD is the safe start position, so apply 5 V only after the NUCLEO has booted.

---

## Update Nov 27 (v5): hopper stirrer add-on

Bench result before this change: a jam every 2–3 candies with no wiggle, every ~8 with 5 wiggles of 17°. The candies arch at the nozzle. v5 adds a **dough-hook stirrer** on a third SG90. **Nothing already printed changes.**

| New part | File | Print |
|---|---|---|
| Stirrer cap (bridge on the hopper rim, holds servo 3 upside-down) | `stl/12_stirrer_cap.stl` | as exported (servo plate on the bed), no supports, 3 walls, 15 % infill, ≈1.5 h |
| Dough-hook stirrer | `stl/13_stirrer.stl` | as exported (hub on the bed), 5 mm brim, 4 walls (tine solid), "slow down for small layers" on, ≈30 min |

Design checks (`cad/stirrer.py`): stirrer vs hopper and vs cap = 0 overlap at swing −45°, −20°, 0°, +20°, +45°; minimum tine-to-wall gap 1.77 mm; cap vs cover/hood/sensor carrier/sensor cap = 0; servo 3 body clears the stirrer at all swings. The tine tip stops 3 mm above the bottom of the funnel (≈6 mm above the cover), so it can never push a candy against the rotor.

Firmware: servo 3 on **PB0 (A3) = TIM3_CH3**. `STIR_US_REST 1500`, `STIR_US_SWING 500` (≈ ±45°; do not exceed 550). The stirrer swings only during the LOAD wiggles and parks for MEASURE/RELEASE. `FEED_US_WIGGLE` = LOAD − 190 and `FEED_WIGGLE_CYCLES` = 5 (bench values).

**Power:** three servos need the external 5 V supply. Servo reds to the supply +, servo browns to the supply − **and** a NUCLEO GND, 1000 µF across the servo supply. Never connect the supply to the NUCLEO 5V/E5V/VIN pins.

---

## Update Nov 27 (Phase 2): chute, six colour bins, frame

Order of bins (firmware index): 0 Red, 1 Green, 2 Blue, 3 Yellow, 4 Orange, 5 Brown (brown also gets any candy the sensor is unsure about).

| Part | File | Size (mm) | Print (as exported, no supports) |
|---|---|---|---|
| Chute (servo 2) | `stl/20_chute.stl` | 75 × 40 × 54 | hub flat on the bed, 3 walls, 15 % infill |
| Frame (base + L tower + servo-2 post) | `stl/21_frame.stl` | 171 × 171 × 111 | base on the bed, 3 walls, 15 % infill; the shelves have built-in 45° gussets |
| Bins ×6 | `stl/22_bin_*_*.stl` | 37 × 35 × 30 each | all six on one plate; print each in its own colour if you have it |

How it works: the chute pivots on servo 2, directly under the feeder spout. The candy drops 3 mm into the chute's catch cup and slides down a 30° trough into one of six wedge-shaped bins 27° apart (135° of chute travel). The chute's underside is flat so it prints without supports; that solid wedge also stiffens it.

Design checks (`cad/sorter2.py`): chute vs frame, bins, servo 2, feeder base/bosses, feeder servo, sensor carrier and hopper = 0 overlap at all six bin angles and 12° beyond each end; frame vs every feeder part (base, spacer, cover, hopper, sensor carrier/cap, stirrer cap, feeder servo) = 0; bins vs frame = 0; chute underside 2 mm above the bin rims; chute cup 3 mm below the spout.

Key heights (feeder base top = 0): spout bottom −22, chute cup top −25, trough end −70.6, bin rims −75.6, table −108.6. The machine is ≈ 190 mm tall with the stirrer.

Assembly:
1. Servo 2 into the post on the frame, shaft up, two ear screws.
2. Run the chute test (below) so servo 2 sits at 1500 µs, fit the horn, then press the chute on pointing between the Blue and Yellow bins.
3. Drop the bins into their pockets: R G B Y O BR around the arc (see `drawings/phase2_top.png`).
4. Take the feeder off the test stand, set it into the frame's L corner (the wall lips locate it), and fix it with **2 × M3×16 from below** through the two shelves into the feeder's frame bosses.
5. Servo 2 signal → **PC7 (D9)**, power from the external 5 V supply.
6. Aim the chute at each bin with `[` / `]` in the UART menu and copy the six numbers into `CHUTE_US_INIT`.

Firmware: new colour `COL_BROWN` (teach key `5`); `UNKNOWN` also goes to the brown bin. `CHUTE_US_INIT {750, 1050, 1350, 1650, 1950, 2250}` as a starting point.

Not yet designed: NUCLEO mount (it will bolt to the outside of the frame's +X wall once the board's hole positions are confirmed).

---

## Update Nov 27 (Phase 2, final): works under your EXISTING test stand — no new frame

The frame version above is **not needed** (its files moved to `stl/not_needed_frame_version/`). Print only these two parts:

| Part | File | Size | Print |
|---|---|---|---|
| Chute (servo 2) | `stl/30_chute.stl` | 58 × 40 × 14 mm, 5 cm³ | as exported (slanted underside flat on the bed), no supports |
| Cup tray: 6 cups + servo-2 holder + corner stop | `stl/31_cup_tray.stl` | 95 × 81 × 16 mm, 20 cm³ | flat, no supports |

Everything sits on the table under the stand. The tray's corner stop pushes against the inside face and the +Y end of the stand's −X wall, which puts servo 2 exactly under the spout every time. Cups (around the arc): R G B Y O BR.

Space under the stand is the limit: the spout is 42 mm above the table and an SG90 plus chute needs most of it, so the cups are **14.6 mm tall (≈15 Minis each)**. If you want bigger cups, stand the test stand on something flat and stiff (a book, a box) of height H, set `RISE = H` in `cad/sorter3.py` and re-export: the cups and the servo post get H mm taller; nothing else changes.

Checks (`cad/sorter3.py`): chute vs stand, feeder base, feeder servo, hopper, sensor carrier, servo 2 and tray = 0 at all six cup angles and 12° past each end; tray vs stand and vs servo 2 = 0. Candy clears the spout by 2 mm before it slides (chute floor 7.5 mm under the spout). Chute floor slope 25°.

Assembly: servo 2 into the tray's holder (shaft at the end nearest the cups, 2 ear screws) → run the chute test at 1500 µs → horn on → press the chute on pointing between the B and Y cups → slide the tray under the stand until the stop touches the −X wall's inside face and its end → aim each cup with `[` / `]`, copy the six numbers into `CHUTE_US_INIT`.

### Update Nov 28 – 30b_chute_slide (replaces 30_chute)
Candies stalled in 30_chute: the servo-hub top stuck up through the floor as a flat
~6 mm landing pad with a 2–3 mm step right under the spout. 30b_chute_slide
(cad/chute_slide.py) fixes it: hub kept below the floor, curved "kids' slide" floor
35° → 21°, rounded U cross-section, smooth funnel taper (no square shoulders).
Same hub, pivot and height: cup tray, servo post and CHUTE_US_INIT are unchanged.
Checked: 0 overlap with tray/servo 2/stand/feeder base at all six cups ±12°.
