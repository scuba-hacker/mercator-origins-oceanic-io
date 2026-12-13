#!/usr/bin/env python3
"""Find the best APDS9960 gesture settings using a card as a fixed target.

Usage: python3 tools/apds9960_gesture_sweep.py [--port PORT]

Three passes over the same settings, with a prompt before each:
  empty  nothing near the sensor: lens port reflection and noise
  far    card 2.5 cm above the port: the weakest signal to detect
  near   card 0.5 cm above the port: checks nothing saturates
Takes about 3 minutes a pass. Raw data and a summary go to captures/.
"""

import argparse
import csv
import itertools
import queue
import re
import statistics
import threading
import time
from datetime import datetime
from pathlib import Path

from apds9960_gesture_capture import find_port, read_port, send_settings, serial

GAINS = (1, 2, 4)
DRIVES = (12, 25, 50, 100)      # mA (12 is 12.5)
LENGTHS = (4, 8, 16)            # pulse length, us
PULSES = (4, 8, 16, 32)
CURRENT = (1, 50, 4, 4)         # reference setting, restored until reboot
SETTLE_SECONDS = 0.25
SAMPLE_SECONDS = 0.8
SATURATED = 250
FIFO = re.compile(r"APDS9960_FIFO .*ovf=(\d) .*U=(\d+) D=(\d+) L=(\d+) R=(\d+)")


def command(config, scale=1.0, quiet=40):
    gain, drive, length, pulses = config
    return f"{gain} {drive} 100 {length} {pulses} {scale:.2f} {quiet}"


def measure(link, lines, out, stage, config):
    send_settings(link, lines, command(config))
    time.sleep(SETTLE_SECONDS)
    while not lines.empty():
        lines.get()
    samples, overflows = [], 0
    end = time.monotonic() + SAMPLE_SECONDS
    while time.monotonic() < end:
        try:
            line = lines.get(timeout=0.1)
        except queue.Empty:
            continue
        match = FIFO.search(line)
        if match:
            out.write(f"{stage}\t{command(config)}\t{line}\n")
            overflows += int(match[1])
            samples.append([int(match[i]) for i in range(2, 6)])
    if len(samples) < 10:
        return None
    channels = [sorted(column) for column in zip(*samples)]
    return {"median": [statistics.median(c) for c in channels],
            "top": max(c[int(0.99 * (len(c) - 1))] for c in channels),
            "noise": statistics.pstdev([sum(s) for s in samples]),
            "rate": len(samples) / SAMPLE_SECONDS,
            "overflows": overflows}


def run_pass(link, lines, out, stage, configs):
    results = {}
    for number, config in enumerate(configs, 1):
        print(f"   {stage}: {number}/{len(configs)}  ", end="\r", flush=True)
        result = measure(link, lines, out, stage, config)
        if result:
            results[config] = result
    print(f"\a   {stage}: measured {len(results)} of {len(configs)} settings")
    return results


def rank(empty, far, near):
    rows = []
    for config in near:
        if config not in far:
            continue
        e, f, n = empty[config], far[config], near[config]
        signal = sum(max(0, a - b) for a, b in zip(f["median"], e["median"]))
        rows.append({"config": config, "signal": signal,
                     "noise": e["noise"], "snr": signal / max(e["noise"], 0.5),
                     "idle": max(e["median"]), "near_top": n["top"],
                     "rate": e["rate"],
                     "saturated": max(e["top"], f["top"], n["top"]) >= SATURATED})
    return sorted(rows, key=lambda row: -row["snr"])


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port")
    parser.add_argument("--folder", type=Path,
                        default=Path(__file__).resolve().parents[1] / "captures")
    args = parser.parse_args()
    args.folder.mkdir(exist_ok=True)
    stem = args.folder / f"sweep_{datetime.now():%Y%m%d_%H%M%S}"
    configs = list(itertools.product(GAINS, DRIVES, LENGTHS, PULSES))

    with serial.Serial(args.port or find_port(), 115200, timeout=0.2,
                       write_timeout=2) as link, open(f"{stem}.tsv", "w") as out:
        lines = queue.Queue()
        threading.Thread(target=read_port, args=(link, lines), daemon=True).start()

        input("1/3 Clear everything away from the sensor, then press Enter. ")
        empty = run_pass(link, lines, out, "empty", configs)
        usable = [c for c in empty if empty[c]["top"] < SATURATED]
        input("2/3 Support the card 2.5 cm above the port, then press Enter. ")
        far = run_pass(link, lines, out, "far", usable)
        input("3/3 Support the card 0.5 cm above the port, then press Enter. ")
        near = run_pass(link, lines, out, "near", usable)
        input("Remove the card, then press Enter to restore the usual settings. ")
        send_settings(link, lines, command(CURRENT))

    rows = rank(empty, far, near)
    if not rows:
        raise SystemExit("No setting gave data in all three passes.")
    with open(f"{stem}.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["gain", "drive_mA", "pulse_us", "pulses", *list(rows[0])[1:]])
        for row in rows:
            writer.writerow([*row["config"], *list(row.values())[1:]])

    current = next((r for r in rows if r["config"] == CURRENT), None)
    good = [r for r in rows if not r["saturated"]]
    if not current or current["signal"] < 4:
        raise SystemExit("The card barely registered with the current settings. "
                         f"Check its position and run again. Data: {stem}.csv")
    if not good:
        raise SystemExit(f"Every setting saturated. Data: {stem}.csv")

    # Of the settings within 10% of the best, take the fastest sampling one.
    best = max((r for r in good if r["snr"] >= 0.9 * good[0]["snr"]),
               key=lambda r: r["rate"])
    print("\n gain  mA  us pulses  signal noise   SNR idle near  samples/s")
    for row in [current] + good[:8]:
        g, d, length, pulses = row["config"]
        print(f"{g:5}{d:4}{length:4}{pulses:7}{row['signal']:8.0f}{row['noise']:6.1f}"
              f"{row['snr']:6.0f}{row['idle']:5.0f}{row['near_top']:5}{row['rate']:11.0f}"
              + ("   <- current" if row is current else ""))

    # Thresholds stay as low as the noise allows. Raising them with the signal
    # would give back the extra range.
    scale = max(1.0, 3 * best["noise"] / 6)
    quiet = max(8, round(0.08 * best["rate"]))
    print(f"\nSuggested: {best['snr'] / current['snr']:.1f}x the signal to noise of "
          "the current settings. Try it with real swipes:\n"
          "python3 tools/apds9960_gesture_capture.py --settings "
          f"\"{command(best['config'], scale, quiet)}\"\n\nSaved {stem}.csv")


if __name__ == "__main__":
    main()
