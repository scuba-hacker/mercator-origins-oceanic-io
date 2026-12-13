#!/usr/bin/env python3
"""Record labelled APDS9960 gesture sessions from the Oceanic USB serial port.

Usage: python3 tools/apds9960_gesture_capture.py [--port PORT] [--seconds 30]
Press Enter once; every step then runs by itself, with a beep at each start.
A live meter shows the highest channel, and each swipe is listed, ignored or not.
Needs pyserial. Close any serial monitor first. Every APDS9960 line is saved,
prefixed with the label of the step that was running.
"""

import argparse
import collections
import itertools
import queue
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing: python3 -m pip install pyserial")

DIRECTIONS = ("left", "right", "up", "down")
GET_READY_SECONDS = 5


def find_port():
    ports = [p.device for p in list_ports.comports() if "usbmodem" in p.device
             or "ttyACM" in p.device]
    if len(ports) != 1:
        sys.exit(f"Specify --port. USB serial ports found: {ports or 'none'}")
    return ports[0]


def read_port(link, lines):
    """Read continuously, so the unit never stalls while we wait at a prompt."""
    while link.is_open:
        try:
            line = link.readline()
        except (serial.SerialException, OSError, TypeError):
            return
        if line:
            lines.put(line.decode("ascii", "replace").strip())


event_number = itertools.count(1)  # runs on across all the steps
ACCEPTED = ("LEFT", "RIGHT", "UP", "DOWN")
IGNORED = {"WEAK": "too weak", "AMBIGUOUS": "direction unclear",
           "RETURN": "treated as hand return"}
CANDIDATE = re.compile(r"APDS9960_CANDIDATE result=(\w+) peak=(\d+)")


def say(text):
    """Print a line over the live meter."""
    print(f"\r{text:<70}")


def record(lines, out, label, seconds):
    """Save APDS9960 lines for the given time, showing what the unit sees."""
    while not lines.empty():
        lines.get()
    samples = overflows = 0
    seen = collections.Counter()
    highest = saturated = 0              # whole step
    event_highest = event_saturated = 0  # since the last swipe
    meter_highest, next_meter = 0, 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            line = lines.get(timeout=0.2)
        except queue.Empty:
            line = ""
        if "AHT20 humidity=" in line:
            say("         " + line[line.find("AHT20"):])
        start = line.find("APDS9960_")
        if start >= 0:
            line = line[start:]
            out.write(f"{label}\t{line}\n")
        candidate = CANDIDATE.match(line) if start >= 0 else None
        if start >= 0 and line.startswith("APDS9960_FIFO"):
            samples += 1
            overflows += " ovf=1 " in line
            values = [int(v) for v in re.findall(r" [UDLR]=(\d+)", line)]
            if values:
                top = max(values)
                highest = max(highest, top)
                event_highest = max(event_highest, top)
                meter_highest = max(meter_highest, top)
                saturated += top >= 255
                event_saturated += top >= 255
        elif candidate:
            result, peak = candidate[1], candidate[2]
            seen[result if result in ACCEPTED else "ignored"] += 1
            what = result if result in ACCEPTED else (
                "ignored: " + IGNORED.get(result, result))
            limit = f"  SATURATED x{event_saturated}" if event_saturated else ""
            say(f"   {next(event_number):4}  {what:<32} peak {peak:>3}, "
                f"highest {event_highest:>3}{limit}")
            event_highest = event_saturated = 0
        elif start >= 0 and line.startswith("APDS9960_RECALIBRATE"):
            say("         signal stayed high for 3 s: unit is recalibrating")
        if time.monotonic() >= next_meter:
            state = ("AT THE LIMIT" if meter_highest >= 255 else
                     "" if meter_highest else "no data")
            print(f"\r   {end - time.monotonic():3.0f}s  now {meter_highest:3}/255 "
                  f"{'#' * (meter_highest // 10):<26}{state:<12}", end="", flush=True)
            meter_highest, next_meter = 0, time.monotonic() + 0.25
    say(f"   Highest channel {highest} of 255, {saturated} samples at the limit")
    return samples, overflows, seen


def send_settings(link, lines, settings):
    """Send sensor settings and wait for the unit to confirm them."""
    for _ in range(3):
        while not lines.empty():
            lines.get()
        link.write(f"APDS {settings}\n".encode())
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            try:
                line = lines.get(timeout=0.2)
            except queue.Empty:
                continue
            if "APDS9960_CONFIG ok=" in line and line.endswith(settings):
                if "ok=0" in line:
                    sys.exit(f"The unit rejected settings: {settings}")
                return
    sys.exit("No reply to the settings command. Flash the latest build.")


def wait_for_calibration(lines):
    """Wait until the unit reports that its stationary baseline is ready."""
    print("Waiting for the unit to calibrate.")
    deadline = time.monotonic() + 30
    next_report = 0
    seen = "nothing from the sensor"
    while time.monotonic() < deadline:
        try:
            line = lines.get(timeout=0.2)
        except queue.Empty:
            line = ""
        if "APDS9960_FIFO" in line:
            if " cal=1 " in line:
                print("   Calibrated.")
                return
            seen = ("still calibrating" if " cal=0 " in line
                    else "old firmware without cal=, flash the latest build")
        if time.monotonic() >= next_report:
            print(f"   {seen}...")
            next_report = time.monotonic() + 3
    sys.exit(f"Gave up after 30 s: {seen}.")


def step(lines, out, label, seconds, instruction):
    print(f"\n{instruction}")
    for remaining in range(GET_READY_SECONDS, 0, -1):
        print(f"   starting in {remaining}...", end="\r", flush=True)
        time.sleep(1)
    print(f"\a   GO - {seconds} seconds          ")
    samples, overflows, seen = record(lines, out, label, seconds)
    print(f"\a   STOP. {samples} samples, {overflows} flagged FIFO overflow")
    print("   Detections:", dict(seen) or "none")
    if not samples:
        print("   No data: check the gesture test build is flashed and running.")
    return label, seen


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port")
    parser.add_argument("--seconds", type=int, default=30,
                        help="length of each swiping step")
    parser.add_argument("--settings", help="sensor settings from the sweep, as "
                        '"gain driveMA boost pulseUs pulses scale quiet"')
    parser.add_argument("--fingers", action="store_true",
                        help="record slower swipes with 2 or 3 fingers")
    parser.add_argument("--close", action="store_true",
                        help="record swipes very close to the lens port")
    args = parser.parse_args()
    how = ("with 2 or 3 fingers together, at a relaxed speed" if args.fingers
           else "repeatedly")

    folder = Path(__file__).resolve().parents[1] / "captures"
    folder.mkdir(exist_ok=True)
    suffix = ("_fingers" if args.fingers else "") + ("_close" if args.close else "")
    if args.close:
        how += " very close to the port"
    path = folder / f"gesture_{datetime.now():%Y%m%d_%H%M%S}{suffix}.tsv"

    with serial.Serial(args.port or find_port(), 115200, timeout=0.2) as link, \
            path.open("w") as out:
        lines = queue.Queue()
        threading.Thread(target=read_port, args=(link, lines), daemon=True).start()
        input("Press Enter to begin. ")
        link.write(b"\n")  # tells the unit that a host is listening
        if args.settings:
            send_settings(link, lines, args.settings)
        wait_for_calibration(lines)
        results = [step(lines, out, "still", 5, "Do not touch or approach the unit.")]
        for direction in DIRECTIONS:
            results.append(step(lines, out, direction, args.seconds,
                 f"Swipe {direction.upper()} {how}, about one every 2 s. "
                 "Bring your hand back well away from the sensor."))
        results.append(step(lines, out, "noise", 30, "Handle the unit as you normally would "
             "(tilt, move, press buttons) without gesturing."))
    print("\nDetections by step:")
    for label, seen in results:
        print(f"   {label:6} {dict(seen) or 'none'}")
    print(f"\nSaved {path}")


if __name__ == "__main__":
    main()
