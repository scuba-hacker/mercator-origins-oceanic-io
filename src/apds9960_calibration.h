#pragma once

#include <Arduino.h>

// Generated defaults. tools/apds9960_calibrate.py replaces this matrix after
// calibration against known colours. Inputs are R/C, G/C, B/C and a bias.
static constexpr float APDS9960_COLOUR_MATRIX[3][4] = {
    {-6.00198177f, -8.48805186f, -7.46396336f, 7.99164836f},
    {-15.5798472f, -16.586769f, -16.5799038f, 17.1930911f},
    {-7.81260278f, -8.98446536f, -6.59191957f, 8.54655319f},
};

// begin() uses a 10 ms integration time. The library converts that to four
// 2.78 ms ADC cycles, giving a 12-bit effective saturation level (4095).
static constexpr uint16_t APDS9960_CLEAR_FULL_SCALE = 4095;

inline uint8_t apds9960ToByte(float value)
{
  value = constrain(value, 0.0f, 1.0f);
  return static_cast<uint8_t>(value * 255.0f + 0.5f);
}

inline void calibrateAPDS9960Colour(uint16_t red, uint16_t green,
                                    uint16_t blue, uint16_t clear,
                                    uint8_t &displayRed,
                                    uint8_t &displayGreen,
                                    uint8_t &displayBlue)
{
  if (clear == 0)
  {
    displayRed = displayGreen = displayBlue = 0;
    return;
  }

  const float input[4] = {
      static_cast<float>(red) / clear,
      static_cast<float>(green) / clear,
      static_cast<float>(blue) / clear,
      1.0f,
  };

  float output[3] = {};
  for (int row = 0; row < 3; ++row)
    for (int column = 0; column < 4; ++column)
      output[row] += APDS9960_COLOUR_MATRIX[row][column] * input[column];

  displayRed = apds9960ToByte(output[0]);
  displayGreen = apds9960ToByte(output[1]);
  displayBlue = apds9960ToByte(output[2]);
}

inline uint8_t normaliseAPDS9960Clear(uint16_t clear)
{
  const uint16_t clamped = min(clear, APDS9960_CLEAR_FULL_SCALE);
  return static_cast<uint8_t>((static_cast<uint32_t>(clamped) * 100U +
                               APDS9960_CLEAR_FULL_SCALE / 2U) /
                              APDS9960_CLEAR_FULL_SCALE);
}
