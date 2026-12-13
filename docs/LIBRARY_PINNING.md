# Library pinning

Status at 13 December 2026.

Pin `AsyncTCP` now, and `ESPAsyncWebServer` as a precaution. Both are third-party, unpinned and compiled into the firmware.

`PNGdec` and `SimpleFTPServer` are already pinned.

## Unpinned libraries

"Your copy" is the working `.pio/libdeps` folder. "Fresh download" is a scratch clone built from nothing.

| Library | Your copy | Fresh download | Action |
|---|---|---|---|
| `AsyncTCP` | 3.4.10 | 3.6.1, source differs | **Pin to 3.4.10** |
| `ESPAsyncWebServer` | `ad3741d` | `ad3741d` | Pin to `ad3741d` |
| `TFT_eSPI` (your fork, branch) | `8591c8f` | `38de990`, same source apart from fonts | Optional |
| `AsyncElegantOTA`, `WebSerial`, `TinyGPSPlus` (your forks) | current | same commit | Leave |
| `mapscreen-t4-class`, `mapscreen-ex-class`, `nav-waypoints` (yours) | your work | latest on GitHub | Leave, so your changes flow through |
| `LilyGo-AMOLED-Series` (your fork, branch) | `504f049` | `504f049` | Leave |

## Pinning without duplicates

- In `platformio.ini`, use `esp32async/AsyncTCP@3.4.10` and move that line above `ESPAsyncWebServer`. The web server also depends on `AsyncTCP`, and could otherwise pull in a second, newer copy.
- Use `https://github.com/me-no-dev/ESPAsyncWebServer#ad3741d` for the web server.
- After any pin, build a fresh clone and check there is only one folder per library.

Your working copy still has a leftover `PNGdec@src-e297c26ee11ed8518adab2b1f86c84be` folder holding unpatched 1.1.7. Delete it before your next build.
