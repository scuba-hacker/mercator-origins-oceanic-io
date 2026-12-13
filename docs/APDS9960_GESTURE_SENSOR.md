# APDS9960 gesture sensor

Status at 12 December 2026.

## Flags

Both are compile-time constants near the top of `src/main.cpp`.

| Flag | Effect |
|---|---|
| `testGestureSensor` | `true`: gesture detection, counter screen and serial diagnostics. Some map redraws are suppressed. `false`: none of this. |
| `gestureLongRange` | `true`: 100 mA LED drive. `false`: 50 mA. The counter screen shows which at the bottom. |

There is no separate flag for the screen alone: without it the gestures would only be visible over serial, and nothing else uses them yet.

## Two range options, to compare when diving

| | `gestureLongRange=false` (50 mA) | `gestureLongRange=true` (100 mA) |
|---|---|---|
| Range underwater | Surface of the port to 1 cm | More than at 50 mA (distance not measured) |
| Direction | Best so far; one to three fingers, fast or slow | May not be quite as good |
| Build | `build-archive/gesture_50mA.bin` | `build-archive/gesture_100mA.bin` |

These are observations from underwater use; there is no underwater capture data. Changing option means flashing the other build. `gestureLongRange` is `true` in the current source.

The 50 mA behaviour is also in the local git tag `gesture-underwater-v2` (from before the flags existed):

```bash
git restore --source=gesture-underwater-v2 -- src tools docs patches platformio.ini pre-build-script.py
```

The older tag `gesture-underwater-v1` compared the two halves of each swipe: under 2 cm, single fast finger only. Tags are local, `build-archive/` is ignored by git and `captures/` is not in the tags.

## Where we are

Four-direction swipe detection works underwater with the sensor inside the GoPro lens port. It is still a diagnostic feature: it counts and logs swipes but does not control anything.

### Not yet done

1. **Choose between 50 mA and 100 mA** after trying both on dives.
2. **Test single swipes in mixed order** with a natural hand return. The capture script repeats one direction per step.
3. **Explain one weak in-air capture.** `gesture_20261212_193213_close.tsv` (50 mA, edge method) had left 28 of 28 right, but right 10 of 18 and up 3 of 14, and no down steps. The cause is unknown.
4. **Decide what the gestures control.**

`writeLogToSerial` in `src/main.cpp` is also `true`, marked as temporary from the boot-loop investigation.

## Direction method

Read from the edges of each swipe (see "How the classifier works"). Close up, the channels level off at about the same values on every swipe, so the middle carries little direction. Offline comparison on the in-air captures used to choose it, before the return rule, with thresholds chosen on the same data:

| Captures | First against second half: correct / wrong / ignored | Edges: correct / wrong / ignored |
|---|---|---|
| Very close, one finger (102 events) | 39% / 1% / 60% | 98% / 2% / 0% |
| 2 or 3 fingers, mostly left and right (42 events) | 40% / 14% / 45% | 79% / 21% / 0% |
| Single finger, normal range (603 events) | 96% / 4% / 0% | 96% / 4% / 0% |

## Testing without USB

The screen shows four large swipe counters (U, L, R, D), with the last swipe's counter in green. No computer is needed. Counts reset on reboot, and ignored swipes are not counted.

The baseline is taken silently in the first 0.2 s after boot, with no on-screen prompt. Underwater the lens port reflection changes: a lower reflection is followed within seconds, and a higher one triggers a recalibration after about 3 s.

## Sensor settings

| Parameter | Firmware default |
|---|---|
| LED drive | 100 mA or 50 mA (`gestureLongRange`) |
| LED boost | 100% (not swept) |
| Gesture gain | 1x |
| Pulse length | 4 us |
| Pulse count | 4 |
| Classifier threshold scale | 1 |
| Quiet run, in samples | 40 |

Thresholds are in raw counts. Scaling them up with the signal (3.43, as first suggested by the sweep) gives back the extra range. Replaying `gesture_20261212_183347.tsv`:

| Scale | Peak needed | Wrong direction |
|---|---|---|
| 1 | 40 | 8 |
| 1.5 | 60 | 5 |
| 2 | 80 | 4 |
| 3.43 | 137 | 2 |

To try another scale without reflashing:

```bash
python3 tools/apds9960_gesture_capture.py --settings "1 50 100 4 4 2 40"
```

Sweep results with a card as the target (`captures/sweep_20261212_182749.csv`):

| | 12.5 mA | 50 mA |
|---|---|---|
| Card signal at 2.5 cm, summed counts | 14 | 48 |
| Signal to noise | 7 | 27 |
| Highest channel, card at 0.5 cm | 44 | 164 |

15 of 144 combinations avoided saturation. During real swipes at 50 mA the highest channel reached 240 of 255, so there is little room for more light. The sampling rate is about 515 datasets per second.

## How the classifier works

It is in `src/apds9960_gesture.h`, with no Arduino dependencies so that captures can be replayed through it on a PC. The counts below are at scale 1.

1. Average each raw channel (U, D, L, R) over the first 0.2 s, silently. This removes the lens port reflection. The baseline then follows slow drift while nothing is near.
2. Subtract the baseline from each sample and sum the positive excess over the four channels.
3. A swipe starts when the sum reaches 12 and ends after 40 samples at 6 or below.
4. Ignore swipes with a peak sum under 25.
5. Compare the balance between opposing channels on the leading edge (10% to 70% of the peak) with the trailing edge (70% to 10%). The middle is left out: a close hand or several fingers cover the whole sensor and the balance there hardly changes.
6. The U/D pair gives right (positive change) or left. The L/R pair gives down (positive) or up. The sensor is mounted 90 degrees clockwise. Left and right are as seen from the front of the mapping pod, with the sensor on the back.

   All captures up to `185258` were labelled with left and right the other way round, so replaying them now scores those two steps as reversed.
7. The axis with the larger change wins. If both changes are under 0.05 the swipe is ambiguous.
8. A swipe opposite to one accepted less than 0.7 s earlier is ignored as the hand returning (logged as `RETURN`). This also means a deliberate reversal has to wait 0.7 s.

Replayed wrong detections with and without step 8:

| Capture | Cut-off 40, without | Cut-off 25, without | Cut-off 25, with |
|---|---|---|---|
| `183347` | 8 | 27 | 2 |
| `184430` | 1 | 2 | 1 |

A signal that stays high for about 3 s restarts calibration.

## Tools and serial protocol

| Tool | Purpose |
|---|---|
| `tools/apds9960_gesture_capture.py` | One Enter, then unattended: 5 s still, 30 s each of left, right, up, down, then 30 s of handling. Shows a live signal meter and every swipe, accepted or ignored, and saves to `captures/`. |
| `tools/apds9960_gesture_sweep.py` | Card as fixed target: nothing present, 2.5 cm, 0.5 cm. Ranks gain, drive, pulse length and pulse count, about 3 minutes a pass. |

Close any serial monitor first. Both need `pyserial`. The unit's display is not needed.

Serial lines from the firmware:

- `APDS9960_FIFO`: every dataset. `t` is the read time shared by a batch, `ovf` means datasets were lost, `cal` means the baseline is ready.
- `APDS9960_BASELINE`, `APDS9960_RECALIBRATE`: calibration.
- `APDS9960_CANDIDATE`: every completed swipe, including rejected ones, with its measurements.
- `APDS9960_GESTURE`: accepted swipes.
- `APDS9960_CONFIG`: reply to a settings command.

Settings command: `APDS gain driveMA boost pulseUs pulses scale quietSamples`.

## Results by capture

All on 12 December 2026, in air, inside the lens port. File names start `gesture_20261212_`.

| File | Settings | Result |
|---|---|---|
| `174539` | 12.5 mA | Old firmware, one swipe per step. Replayed: down correct, left reported as right (cause unknown), up partly correct. |
| `175325` | 12.5 mA | Old firmware. Used to tune the thresholds. Replayed: 99 correct, 1 wrong. |
| `180333` | 12.5 mA | Partial run: 87 correct, 3 wrong, many extra weak events. Swipes less carefully performed. |
| `180645` | 12.5 mA | Stopped early: 4 wrong. Swipes less carefully performed. |
| `180722` | 12.5 mA | 115 correct, 0 wrong, 5 weak. |
| `183347` | 50 mA, scale 3.43 | 171 correct, 0 wrong, 14 weak. |
| `184430` | 50 mA, scale 1 | 119 correct, 0 wrong, 26 weak (mostly real swipes at the edge of range). Replayed with the peak cut-off at 30: 136 correct, 2 wrong, but without the return rule the same cut-off adds many wrong detections to `183347`. Up to about 2 cm. |
| `185258` | 50 mA, cut-off 25, return rule | 137 correct, 0 wrong, 14 weak, 1 ambiguous. 29 of the correct ones peaked under 40. 2 to 2.5 cm. |

Swipe technique matters. A clean pass, with the hand then leaving the sensor's view, works much better than a casual one.

## Reading humidity and temperature alongside gestures

Approach 1 is implemented in `readHumiditySensor()` (`src/main_sensor_code.cpp`), so the AHT sensor stays on during gesture detection. **Not yet tested on the device.** `gesture_50mA.bin` and `gesture_100mA.bin` were built before this and have the humidity sensor off.

### The problem

`Adafruit_AHTX0::getEvent()` starts a measurement, then loops on `delay(10)` until the sensor is no longer busy (about 80 ms). The main loop stops for that time; captures showed a gap of about 107 ms every 5 s. The gesture FIFO holds 32 datasets, about 62 ms at 515 per second, so each read lost data. A swipe lasting 120 to 200 ms that overlaps a read can be missed or given the wrong direction.

### Approaches

| Approach | How | For | Against |
|---|---|---|---|
| **1. Split the read (recommended)** | Send the measure command, return to the loop, collect the result 80 ms or more later. | Removes the wait. Same thread, so no locking. Keeps the 5 s interval. | The Adafruit library has no call for this, so the command and result need direct I2C code, as the gesture FIFO already does. |
| 2. Read only when no swipe is in progress | Postpone the read while the classifier is collecting a swipe. | Small change. | A swipe that starts during the 80 ms wait is still damaged. |
| 3. Read less often | Every 60 s instead of 5 s. | One-line change. Humidity in the pod changes slowly. | The loss still happens, only less often. Can be combined with 2. |
| 4. Separate FreeRTOS task | Read the AHT in its own task. | Keeps the library. | Two tasks share the I2C bus, so every access needs a lock. Harder to get right and to debug. |
| 5. Slow the gesture sampling | Set the gesture wait time (`GWTIME`) so that 32 datasets span more than 110 ms, about 2.8 ms or more. | The FIFO holds everything through a read. | Data is processed late, sample-count limits need rescaling, and fewer samples per swipe edge may weaken direction. Needs new captures. |

### Approach 1 in outline

The sensor is at I2C address `0x38`, on the same bus as the APDS9960.

1. Every 5 s, write `0xAC 0x33 0x00` and note the time.
2. On a later pass, once at least 80 ms have gone by, read 6 bytes. If bit 7 of the first byte is set, it is still busy: try again on the next pass, and give up after about 200 ms.
3. Humidity is the next 20 bits times 100 / 2^20. Temperature is the 20 bits after that times 200 / 2^20, minus 50. This is the same conversion the library uses.

The library's `begin()` can still do the initialisation.

### How to check it

Run `tools/apds9960_gesture_capture.py`. It reports FIFO overflows for each step, which should stay at zero with the humidity sensor enabled.

## Other things that block the main loop

The FIFO fills in about 62 ms, so anything that holds the loop longer than that loses data. Found by reading the code on 12 December 2026; only the first row has been measured.

| What | When | Time | Effect |
|---|---|---|---|
| Gesture counter screen redraw (full 600x450 push) | When a count or the highlight changes (was every 200 ms) | Loop gap about 63 ms (captures `192059` to `193213`, before the change) | Started just after the FIFO is emptied. If something else draws over the counters, they return at the next swipe. |
| Map redraw (`drawDiverOnBestFeaturesMapAtCurrentZoom`) | Location messages from Mako, buttons, track and trace tests | Not measured. A full screen push plus drawing, so probably over 62 ms. | Suppressed for Mako messages while a sensor test is active. **Not** suppressed for buttons or the web tests. Matters if gestures are ever used with the map shown. |
| PNG decode from LittleFS (`drawPNG`) | Only when the map image changes; zoom and tile changes reuse the decoded image | Not measured, probably hundreds of ms | Data lost during a map change. |
| Button handling `delay()` calls | Some button actions | 800 ms and longer | Data lost during the action. |
| FTP transfer, OTA update | On demand | Long | OTA turns the sensors off. |

There is no SD card access in the application or the map libraries.

The map code already prints `TIMING: drawPNG=...` and `DRAW TIMING (us): ... TOTAL=...` over serial, so the two unmeasured rows can be measured by changing maps with USB connected.

Ways to reduce the rest, not implemented:

- If gestures are to control the map, read the gesture FIFO from its own task, or slow the sampling (`GWTIME`) so the FIFO holds more time. A task shares the I2C bus, so it needs a lock.

## Earlier approaches and lessons

- The library's `readGesture()` gave nothing useful here, so the FIFO is read directly over `DEV_I2C` (`GSTATUS` 0xAF, `GFLVL` 0xAE, FIFO from 0xFC). The library (Adafruit APDS9960 1.3.1) is unpatched.
- At the library's default optical settings all four channels read 255 from the lens port reflection.
- The first classifier thresholded the channel ratios. It detected movement but gave many false positives, and tightening it stopped all detections. It measured "travel" to a sample in the quiet tail, not to the other side of the sweep, and most right swipes were reported as left.
- Reading the humidity sensor with the library blocked the loop for about 107 ms every 5 s and overflowed the FIFO. The read is now split in two (see above).

## Files

- `src/apds9960_gesture.h`: classifier.
- `src/main_sensor_code.cpp`: sensor setup, FIFO reading, settings command, diagnostic panel.
- `src/main.cpp`: feature flags and polling interval.
- `src/main_esp_now_message_code.cpp`: suppresses some redraws during sensor tests.
- `tools/`: capture and sweep scripts.
- `captures/`: raw data.

None of this work is committed to git yet.
