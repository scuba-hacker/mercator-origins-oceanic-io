# APDS9960 colour sensor work

## Purpose

This work added experimental APDS9960 colour sensing to the T4 map screen. It provides:

- raw red, green, blue and clear-channel readings;
- a colour swatch beneath the map scale bar that approximates the detected colour;
- the raw clear-channel value beneath the swatch;
- a macOS browser application for collecting reference samples and generating a colour-correction matrix;
- a feature flag that removes the experimental acquisition, serial output and display elements when disabled.

The device is expected to be powered for no more than three hours at a time. No special duty-cycle or thermal handling was considered necessary for the colour test at that duration.

## Feature flag and current state

The feature is controlled near the top of `src/main.cpp`:

```cpp
const bool testColourSensor = false;
```

It is currently disabled. When enabled, the flag controls all of the following:

- the APDS9960 colour engine;
- periodic RGBC acquisition;
- the machine-readable USB serial stream;
- the detected-colour rectangle;
- the raw clear-light display.

The map-screen class is told whether the test is active with `setColourSensorTestEnabled()`.

## Raw readings

The APDS9960 returns four unsigned 16-bit values:

- `R`, `G`, and `B` are the responses of the three filtered colour channels;
- `C` is the unfiltered clear channel and is the best available measure of total incident light;
- the values are ADC counts, not lux and not 8-bit display colour values;
- their useful maximum depends on integration time and gain.

The library's `begin()` configuration uses a nominal 10 ms integration time. This corresponds to four 2.78 ms ADC cycles and an effective full-scale value of 4095. The normalization function in `src/apds9960_calibration.h` therefore maps clear readings as follows:

```text
percentage = clamp(clear, 0, 4095) * 100 / 4095
```

During testing the ambient illumination was low, so the percentage was usually close to zero and was not useful on screen. The UI was consequently changed to show the raw clear value instead. The normalization function remains available in the code.

Colour cannot be obtained by directly truncating the 16-bit R, G and B channels. The three channels vary with illumination, sensor response, optical materials and geometry. The firmware first forms illumination-independent ratios `R/C`, `G/C`, and `B/C`, then applies a fitted 3-by-4 matrix to produce display RGB values.

## Firmware data path

The principal implementation is in:

- `src/main_sensor_code.cpp` — sensor initialization, acquisition and serial output;
- `src/apds9960_calibration.h` — calibration matrix, RGB conversion and clear normalization;
- `patches/MapScreen_T4_light.py` — reproducible changes to the external map-screen class;
- `pre-build-script.py` — applies the map-screen patch during a PlatformIO build.

With `testColourSensor` enabled, the sensor is read every 100 ms when colour data is ready. Each valid reading is emitted at 115200 baud in this form:

```text
APDS9960_RAW R=123 G=234 B=198 C=742
```

This serial line deliberately uses `Serial.printf()` directly. It therefore does not depend on the general `writeLogToSerial` diagnostic switch. Earlier in the work no calibration readings were received because only diagnostic data was being written; changing `writeLogToSerial` appeared to fix that version, after which the dedicated machine-readable stream was added.

The calibrated display RGB and raw clear value are passed to the map-screen `setLight()` method. The map-screen patch draws the colour rectangle under the scale bar and immediately copies the composite sprite to the display. Immediate copying was added because normal map-screen refresh timing could cause a noticeable delay.

While either sensor test is active, selected ESP-NOW map redraws are suppressed so that the test display is not immediately overwritten.

## macOS calibration application

The application is `tools/apds9960_calibrate.py`. It requires Python 3 and pyserial:

```sh
python3 -m pip install pyserial
python3 tools/apds9960_calibrate.py
```

It starts a local server on `127.0.0.1:8765` and opens two browser tabs:

1. The calibration tab contains the serial-port picker, connection status, detected-colour swatch, live raw values, sample count and matrix-generation controls.
2. The reference-colour tab fills the screen with a selectable reference colour. A small swatch palette is fixed at the top of the page.

The serial picker prefers the first device path beginning with `/dev/cu.usb`.

The reference palette contains greys, a range of hues at several saturation/value levels, and a final row containing red, green, blue, cyan, magenta, yellow, black and white. Use the arrow keys to move through the grid. Enter or Space captures the selected reference colour together with the latest sensor reading.

Both tabs use the same Python process and shared state, so the calibration side knows which displayed reference colour was captured. Capture is disabled and rejected unless a serial device is connected and at least one valid `APDS9960_RAW` reading has arrived.

## Calibration procedure

1. Build firmware with `testColourSensor` set to `true` and flash it to the T4.
2. Start the Python calibration application.
3. Select the USB serial device and click **Connect**.
4. Confirm that raw R, G, B and Clear values update and that the detected-colour swatch changes.
5. Open the reference-colour tab on the Mac display.
6. Select a reference swatch with the arrow keys.
7. Point the device sensor at the displayed colour, keep the geometry steady, and press Enter or Space.
8. Repeat across a well-spaced set of colours. At least four non-dark colours are required; substantially more samples distributed through the palette are preferable.
9. Return to the calibration tab and select **Generate firmware calibration**.
10. The application fits the RGB matrix and rewrites `APDS9960_COLOUR_MATRIX` in `src/apds9960_calibration.h`.
11. Rebuild and flash the firmware, then validate it against colours that were not used for fitting.

The generated matrix uses least-squares fitting with features `[R/C, G/C, B/C, 1]` and target sRGB channels normalized to 0–1. Output channels are clamped before conversion to 0–255.

## Hardware caveat and future work

The LED fitted close to the sensor on the Adafruit development board can contaminate colour measurements, particularly through nearby reflective mechanical parts. A future serious calibration should disable or physically mask that LED and should keep screen brightness, viewing angle, sensor distance and ambient light fixed.

The clear channel is presently shown as a raw ADC count. If a user-facing 0–100 light scale is restored, it should ideally be calibrated to the actual optical assembly and expected environment rather than treating the ADC saturation value as a perceptual light scale.

