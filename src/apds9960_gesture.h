#pragma once

// Swipe classifier for the APDS9960 behind the GoPro lens port.
// No Arduino dependencies, so captured data can be replayed through it on a PC.
//
// Each channel's idle reading is subtracted from the raw value. A swipe is a run
// of samples where the summed excess is above the noise. Its direction comes
// from how the balance between opposing channels differs between the leading
// and trailing edges of the run.

#include <math.h>
#include <stdint.h>
#include <string.h>

class Apds9960Gesture
{
public:
  enum Result { NONE, CALIBRATED, LEFT, RIGHT, UP, DOWN, WEAK, AMBIGUOUS, TOO_LONG, RETURN };

  // Tuned on the captures of 12 December 2026, see docs/APDS9960_GESTURE_SENSOR.md
  static constexpr int kStartExcess = 12;     // summed excess that starts a swipe
  static constexpr int kQuietExcess = 6;      // at or below this counts as quiet
  static constexpr int kQuietSamples = 40;    // quiet run that ends a swipe (~80 ms)
  static constexpr int kMinSamples = 16;
  static constexpr int kMinPeak = 25;         // weaker than this is too close to the noise
  static constexpr float kMinShift = 0.05f;   // change in channel balance
  static constexpr int kMaxSamples = 1500;    // ~3 s
  static constexpr uint32_t kCalibrationMs = 200;
  // An opposite swipe this soon after an accepted one is the hand coming back.
  static constexpr uint32_t kReturnMs = 700;

  // Details of the most recently completed swipe
  int peak = 0;
  int samples = 0;
  float shiftUd = 0.0f;
  float shiftLr = 0.0f;

  float baseline[4] = {};

  // For other sensor settings: scale multiplies the three count thresholds, and
  // quiet is the number of samples in ~80 ms. Starts a new calibration.
  void configure(float scale, int quiet)
  {
    startExcess = (int)lroundf(kStartExcess * scale);
    quietExcess = (int)lroundf(kQuietExcess * scale);
    minPeak = (int)lroundf(kMinPeak * scale);
    quietSamples = quiet;
    minSamples = (int)lroundf(quiet * (float)kMinSamples / kQuietSamples);
    restartCalibration();
  }
  bool calibrated() const { return isCalibrated; }

  Result add(const uint8_t raw[4], uint32_t nowMs)
  {
    if (!isCalibrated)
      return calibrate(raw, nowMs);

    uint8_t excess[4];
    int total = 0;
    for (int i = 0; i < 4; ++i)
    {
      const int e = (int)lroundf(raw[i] - baseline[i]);
      excess[i] = e > 0 ? e : 0;
      total += excess[i];
    }

    if (!active && total <= quietExcess)
    {
      length = 0;
      // Follow slow drift, only while nothing is near the sensor.
      for (int i = 0; i < 4; ++i)
        baseline[i] += 0.002f * (raw[i] - baseline[i]);
      return NONE;
    }

    if (length == kMaxSamples)
    {
      // Something is parked over the sensor, or the idle level has moved.
      restartCalibration();
      return TOO_LONG;
    }
    memcpy(buffer[length++], excess, 4);
    if (total >= startExcess)
      active = true;
    if (total > quietExcess)
      lastLoud = length - 1;

    if (!active || length - 1 - lastLoud < quietSamples)
      return NONE;

    const int count = lastLoud + 1;
    active = false;
    length = 0;
    if (count <= minSamples)
      return NONE;
    const Result result = classify(count);
    if (result < LEFT || result > DOWN)
      return result;
    if (lastAccepted != NONE && nowMs - lastAcceptedMs < kReturnMs &&
        opposite(result, lastAccepted))
      return RETURN;
    lastAccepted = result;
    lastAcceptedMs = nowMs;
    return result;
  }

private:
  int startExcess = kStartExcess;
  int quietExcess = kQuietExcess;
  int minPeak = kMinPeak;
  int quietSamples = kQuietSamples;
  int minSamples = kMinSamples;
  uint8_t buffer[kMaxSamples][4];
  int length = 0;
  int lastLoud = 0;
  bool active = false;
  bool isCalibrated = false;
  uint32_t calibrationStarted = 0;
  uint32_t calibrationCount = 0;
  float calibrationSum[4] = {};

  Result lastAccepted = NONE;
  uint32_t lastAcceptedMs = 0;

  static bool opposite(Result a, Result b)
  {
    return (a == LEFT && b == RIGHT) || (a == RIGHT && b == LEFT) ||
           (a == UP && b == DOWN) || (a == DOWN && b == UP);
  }

  void restartCalibration()
  {
    active = isCalibrated = false;
    length = 0;
    calibrationCount = 0;
    memset(calibrationSum, 0, sizeof(calibrationSum));
  }

  Result calibrate(const uint8_t raw[4], uint32_t nowMs)
  {
    if (calibrationCount == 0)
      calibrationStarted = nowMs;
    for (int i = 0; i < 4; ++i)
      calibrationSum[i] += raw[i];
    ++calibrationCount;
    if (nowMs - calibrationStarted < kCalibrationMs || calibrationCount <= 20)
      return NONE;
    for (int i = 0; i < 4; ++i)
      baseline[i] = calibrationSum[i] / calibrationCount;
    isCalibrated = true;
    return CALIBRATED;
  }

  int total(int i) const
  {
    return buffer[i][0] + buffer[i][1] + buffer[i][2] + buffer[i][3];
  }

  // (a - b) / (a + b) over samples [from, to)
  float balance(int a, int b, int from, int to) const
  {
    int32_t sumA = 0, sumB = 0;
    for (int i = from; i < to; ++i)
    {
      sumA += buffer[i][a];
      sumB += buffer[i][b];
    }
    return (float)(sumA - sumB) / (sumA + sumB > 0 ? sumA + sumB : 1);
  }

  Result classify(int count)
  {
    samples = count;
    peak = 0;
    for (int i = 0; i < count; ++i)
      if (total(i) > peak) peak = total(i);

    // Compare the balance as the hand arrives with the balance as it leaves.
    // The middle is left out: a close hand or several fingers cover the whole
    // sensor, and the balance there hardly changes.
    const float low = 0.1f * peak, high = 0.7f * peak;
    int inFrom = 0, outTo = count - 1;
    while (inFrom < count - 1 && total(inFrom) < low) ++inFrom;
    while (outTo > 0 && total(outTo) < low) --outTo;
    int inTo = inFrom, outFrom = outTo;
    while (inTo < count - 1 && total(inTo) < high) ++inTo;
    while (outFrom > 0 && total(outFrom) < high) --outFrom;
    shiftUd = balance(0, 1, outFrom, outTo + 1) - balance(0, 1, inFrom, inTo + 1);
    shiftLr = balance(2, 3, outFrom, outTo + 1) - balance(2, 3, inFrom, inTo + 1);

    if (peak < minPeak)
      return WEAK;
    const float ud = fabsf(shiftUd), lr = fabsf(shiftLr);
    // Sensor is mounted 90 degrees clockwise: its U/D pair sees device
    // left/right, and its L/R pair sees device up/down. Left and right are as
    // seen from the front of the mapping pod, with the sensor on the back.
    if (ud < kMinShift && lr < kMinShift)
      return AMBIGUOUS;
    if (ud >= lr)
      return shiftUd > 0 ? RIGHT : LEFT;
    return shiftLr > 0 ? DOWN : UP;
  }
};
