# M&M's Minis Color Sorter

A fully automatic desktop machine that sorts **M&M's Minis into 6 colors** (red, orange, yellow, green, blue, brown).

An STM32 NUCLEO-L476RG reads each candy with a TCS34725 color sensor and steers a servo chute into the right cup.

Everything is 3D printed (PLA) and programmed in C with STM32CubeIDE + HAL.

> Status: sorts all six colors in my bench tests. Sorting accuracy over a large batch has **not** been measured yet.
> This is a student project (microcontrollers course). Expect rough edges.

## Project Demonstration

Watch the M&M's Minis Color Sorter in action!

https://github.com/user-attachments/assets/6ce680fc-9188-430d-b24f-41d488d1c4a4

## How it works

1. **Hopper + stirrer:** a small servo-driven hook keeps the candies from bridging over the outlet.
2. **Feeder (servo 1):** a rotor with a single pocket picks up one candy at the hopper hole (wiggles to settle it).
3. **Sensor station:** the pocket stops under the TCS34725 in a dark hood. The firmware averages the readings and compares the color ratios (R/C, G/C, B/C) with a table of reference colors (`color_classify.h`).
4. **Chute (servo 2):** a slide chute swings to the cup for that color, then the feeder drops the candy.

## ⚠️ Read this before you build

### Print the parts black (or darken them)

The sensor looks at a small pocket from about 1 cm away, and a light-colored surface in its field of view reflects the LED and swamps the candy color. I printed in **gray PLA**, and at first every candy read the same as an empty pocket. Painting the sensor hole with a black marker cut the empty-pocket reading from C≈1700 to C≈480, and that is what made the colors separable.

So for your build, pick one:

**Option A: print black.** Print the parts around the sensor in **black, matte** filament: sensor carrier (`08`), sensor cap (`09`), feeder cover with its hood (`07`), pocket insert (`06`) and rotor (`05`).

**Option B: printed gray/white like mine? Do what I did.** Color the surfaces the sensor looks through with a **black permanent marker** (matte black paint also works):

1. Paint the inside of the sensor's round hole in the carrier/cover, and the flat area around it.
2. Let it dry, then re-assemble and check the empty-pocket reading in the serial terminal. Mine went from C≈1700 to C≈480, and the candy colors became separable.
3. If your colors still look too alike, also darken the hood walls and the pocket floor, then repeat the check.

**Either way:** keep outside light out. The sensor must see only its own LED reflecting off the candy.

I have not yet tested an all-black print, so treat this as the recommended fix, not a verified result.

### Calibrate your own color table

The reference values in `firmware/Core/Inc/color_classify.h` come **from my machine** (my printer's filament color, my sensor distance, my LED, my hood). Yours will read differently, and the table will probably misclassify until you redo it:

1. Build and flash with the sensor test on (it prints `MEAS C=… R=… G=… B=…` every 100 ms).
2. Put **3 different candies of each color** in the pocket (and one empty reading) and copy the lines into `data/color_samples/red.txt`, `orange.txt`, … `empty.txt`.
3. Run `python tools/make_color_table.py data/color_samples`.
4. Paste the printed `COL_REF[]` block into `color_classify.h`. The script also warns if two colors are too close.

Full walkthrough: [docs/COLOR_CALIBRATION.md](docs/COLOR_CALIBRATION.md).

Also calibrate the servo positions in `sorter_config.h` (feeder load / measure / release, six chute cups).

## Hardware

| Part | Notes |
|---|---|
| STM32 NUCLEO-L476RG | CubeIDE 2.2.0, CubeMX + HAL, C only |
| TCS34725 color sensor | CQRobot TCS34725FN board, I²C, LED on a GPIO |
| 3 × SG90 servo | feeder, chute, stirrer |
| 5 V adapter (3 A) | powers the servos **separately** from the NUCLEO |
| 1000 µF / 10 V electrolytic cap | across the servo 5 V rail |
| PLA, Bambu Lab printer | printed parts in `stl/` |

Pins: servo signals D5 = PB4 (feeder, TIM3_CH1), D9 = PC7 (chute, TIM3_CH2), A3 = PB0 (stirrer, TIM3_CH3); sensor SDA = D14 (PB9), SCL = D15 (PB8), sensor LED = D7 (PA8).

![wiring](docs/images/wiring_schematic_circuit_diagram.png)

![cubemx](docs/images/cubemx_pinout_config.png)

**Power rules**

- Servo red wires go to the **external 5 V rail**, browns to the adapter ground, and that ground is tied to the NUCLEO GND.
- **Never** connect the adapter's 5 V to the NUCLEO 5V / E5V / VIN pins.
- Power up with USB first, then the adapter.

## Printed parts (`stl/`)

Main parts: `03` feeder base, `05` rotor (pick the horn-fit variant that matches your servo horn using `02b`), `06` pocket insert (11.0 / 11.5 / 12.0 / 12.5 mm; pick the one that fits a candy), `07` feeder cover, `08` sensor carrier, `09` sensor cap, `10` test hopper, `12` / `13` stirrer, `30b_chute_slide` chute, `31` cup tray. Measure your candies first with `01_candy_gauge`.

The newer **slide chute** is `30b_chute_slide.stl` (`30_chute.stl` is the first version, which had a bump where candies got stuck). Details: [docs/DESIGN_NOTES.md](docs/DESIGN_NOTES.md).

The parts are generated from one parametric CadQuery source (`cad/params.py`); to adapt them to your candy or servo, change the numbers and rebuild (`cd cad && python build.py`).

## Firmware

`firmware/Core/` holds the files that go into a CubeMX-generated project (`Inc/` and `Src/` of your project):

- `servo.c/.h`: non-blocking servo driver with slew-rate limiting
- `tcs34725.c/.h`: I²C driver for the sensor
- `color_classify.h`: nearest-color classifier (**calibrate this**)
- `sorter_config.h`: every tunable number
- `Src/main.c`: the main loop (feeder sequence, measuring, classifying, aiming the chute). Set `CAL_FEED 1` to aim the feeder with the keyboard

CubeMX settings: TIM3 prescaler 79, period 19999 (1 µs ticks), channels 1–3 in PWM mode; I2C1 on PB8/PB9; USART2 at 115200.

Keep all your code between the `USER CODE` markers so CubeMX regeneration does not delete it.

Debug output on the USART2 serial port (115200 baud): `screen /dev/tty.usbmodemXXXX 115200`.

## Repository layout

```text
cad/        parametric CadQuery source for all parts
stl/ step/  print-ready and CAD files
firmware/   STM32 firmware files
tools/      make_color_table.py (color calibration helper)
data/       example color readings from my machine
docs/       design notes, calibration guide, images
```

## License

Code is MIT (see `LICENSE`). Choose a license for the CAD files and drawings if you want them to be different.
