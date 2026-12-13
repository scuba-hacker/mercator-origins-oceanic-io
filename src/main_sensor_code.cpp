#ifdef BUILD_INCLUDE_MAIN_SENSOR_CODE

#include "apds9960_gesture.h"

void initI2C()
{
  const int gpioSDA = 6;
  const int gpioSCL = 7;

  DEV_I2C->setPins(gpioSDA, gpioSCL);
}

void initHumiditySensor()
{
  ahtStatus = ahtSensor.begin(DEV_I2C);
}

void initColourSensor()
{
  if (!Adafruit_ColourSensor.begin())
    USB_SERIAL_PRINTLN("Unable to init APDS9960 colour");
  else
  {
    colourStatus = true;
    Adafruit_ColourSensor.enableColor(testColourSensor);
    Adafruit_ColourSensor.enableProximity(testGestureSensor);
    if (testGestureSensor)
    {
      // The GoPro lens port strongly reflects the gesture IR illumination.
      // Minimum receiver gain. LED drive is selected by gestureLongRange.
      // 50 mA was the best that did not saturate in air.
      Adafruit_ColourSensor.setGestureGain(APDS9960_GGAIN_1);
      Adafruit_ColourSensor.setLED(APDS9960_LEDDRIVE_12MA,
                                   APDS9960_LEDBOOST_100PCNT);
      // GCONF2: GGAIN 1x, GLDRIVE 100mA (0x00) or 50mA (0x08)
      writeAPDS9960Register(0xA3, gestureLongRange ? 0x00 : 0x08);
      writeAPDS9960Register(0xA6, 0x03); // 4us, four gesture pulses
    }
    Adafruit_ColourSensor.enableGesture(testGestureSensor);
  }
}

uint32_t gestureUpCount = 0;
uint32_t gestureDownCount = 0;
uint32_t gestureLeftCount = 0;
uint32_t gestureRightCount = 0;
uint32_t gestureDisplayUntil = 0;
bool gestureIsDisplayed = false;
bool gesturePanelInitialised = false;
bool gesturePanelDirty = false; // redraw the counters only when they change
const char *currentGestureDirection = "WAITING";
const char *currentGestureSymbol = "-";
uint8_t gestureStatusRegister = 0;
uint8_t gestureFifoLevel = 0;
uint8_t gestureRawUp = 0;
uint8_t gestureRawDown = 0;
uint8_t gestureRawLeft = 0;
uint8_t gestureRawRight = 0;
float gestureUdRatio = 0.0f;
float gestureLrRatio = 0.0f;
Apds9960Gesture gestureClassifier;

void recordGesture(const char *direction, const char *symbol)
{
  if (strcmp(direction, "UP") == 0) ++gestureUpCount;
  else if (strcmp(direction, "DOWN") == 0) ++gestureDownCount;
  else if (strcmp(direction, "LEFT") == 0) ++gestureLeftCount;
  else if (strcmp(direction, "RIGHT") == 0) ++gestureRightCount;

  currentGestureDirection = direction;
  currentGestureSymbol = symbol;
  gestureIsDisplayed = true;
  gestureDisplayUntil = millis() + 1000;
  gesturePanelDirty = true;
  Serial.printf("APDS9960_GESTURE direction=%s U=%lu D=%lu L=%lu R=%lu\n",
                direction, (unsigned long)gestureUpCount,
                (unsigned long)gestureDownCount,
                (unsigned long)gestureLeftCount,
                (unsigned long)gestureRightCount);
}

void processGestureDataset(uint8_t up, uint8_t down, uint8_t left, uint8_t right)
{
  // Raw channel balance, only for the FIFO log line.
  if (up + down > 0 && left + right > 0)
  {
    gestureUdRatio = 100.0f * ((int)up - (int)down) / (up + down);
    gestureLrRatio = 100.0f * ((int)left - (int)right) / (left + right);
  }

  const uint8_t raw[4] = {up, down, left, right};
  const Apds9960Gesture::Result result = gestureClassifier.add(raw, millis());
  const char *outcome = nullptr;
  switch (result)
  {
    case Apds9960Gesture::NONE:
      return;
    case Apds9960Gesture::CALIBRATED:
      currentGestureDirection = "WAITING";
      currentGestureSymbol = "-";
      Serial.printf("APDS9960_BASELINE U=%.1f D=%.1f L=%.1f R=%.1f\n",
                    gestureClassifier.baseline[0], gestureClassifier.baseline[1],
                    gestureClassifier.baseline[2], gestureClassifier.baseline[3]);
      return;
    case Apds9960Gesture::TOO_LONG:
      Serial.println("APDS9960_RECALIBRATE signal never went quiet");
      return;
    case Apds9960Gesture::LEFT:      outcome = "LEFT"; break;
    case Apds9960Gesture::RIGHT:     outcome = "RIGHT"; break;
    case Apds9960Gesture::UP:        outcome = "UP"; break;
    case Apds9960Gesture::DOWN:      outcome = "DOWN"; break;
    case Apds9960Gesture::WEAK:      outcome = "WEAK"; break;
    case Apds9960Gesture::AMBIGUOUS: outcome = "AMBIGUOUS"; break;
    case Apds9960Gesture::RETURN:    outcome = "RETURN"; break;
  }

  // Logged for rejected swipes too, so they can be compared with accepted ones.
  Serial.printf("APDS9960_CANDIDATE result=%s peak=%d dUD=%.2f dLR=%.2f samples=%d\n",
                outcome, gestureClassifier.peak, gestureClassifier.shiftUd,
                gestureClassifier.shiftLr, gestureClassifier.samples);

  if (result == Apds9960Gesture::LEFT) recordGesture(outcome, "<");
  else if (result == Apds9960Gesture::RIGHT) recordGesture(outcome, ">");
  else if (result == Apds9960Gesture::UP) recordGesture(outcome, "^");
  else if (result == Apds9960Gesture::DOWN) recordGesture(outcome, "v");
}

bool readAPDS9960Register(uint8_t address, uint8_t &value)
{
  DEV_I2C->beginTransmission(APDS9960_ADDRESS);
  DEV_I2C->write(address);
  if (DEV_I2C->endTransmission(false) != 0)
    return false;
  if (DEV_I2C->requestFrom((uint8_t)APDS9960_ADDRESS, (uint8_t)1) != 1)
    return false;
  value = DEV_I2C->read();
  return true;
}

bool writeAPDS9960Register(uint8_t address, uint8_t value)
{
  DEV_I2C->beginTransmission(APDS9960_ADDRESS);
  DEV_I2C->write(address);
  DEV_I2C->write(value);
  return DEV_I2C->endTransmission() == 0;
}

void readRawGestureFifo()
{
  constexpr uint8_t GSTATUS_REGISTER = 0xAF;
  constexpr uint8_t GFLVL_REGISTER = 0xAE;
  constexpr uint8_t GFIFO_REGISTER = 0xFC;

  if (!readAPDS9960Register(GSTATUS_REGISTER, gestureStatusRegister) ||
      !readAPDS9960Register(GFLVL_REGISTER, gestureFifoLevel) ||
      gestureFifoLevel == 0)
    return;

  const uint32_t readTime = millis();
  const uint8_t datasets = min(gestureFifoLevel, (uint8_t)32);
  const size_t bytesRequested = datasets * 4U;
  DEV_I2C->beginTransmission(APDS9960_ADDRESS);
  DEV_I2C->write(GFIFO_REGISTER);
  if (DEV_I2C->endTransmission(false) != 0)
    return;

  const size_t bytesReceived = DEV_I2C->requestFrom(
      (uint8_t)APDS9960_ADDRESS, bytesRequested);
  uint8_t dataset[4] = {};
  size_t byteIndex = 0;
  while (DEV_I2C->available() && byteIndex < bytesReceived)
  {
    dataset[byteIndex % 4] = DEV_I2C->read();
    if ((byteIndex % 4) == 3)
    {
      gestureRawUp = dataset[0];
      gestureRawDown = dataset[1];
      gestureRawLeft = dataset[2];
      gestureRawRight = dataset[3];
      processGestureDataset(gestureRawUp, gestureRawDown,
                            gestureRawLeft, gestureRawRight);
      // t is the time of the FIFO read, shared by every dataset in the batch.
      // ovf is GSTATUS.GFOV: the FIFO filled and datasets were lost.
      // If the USB host goes away, writes stall for 100 ms each and gestures are
      // lost. After one stall stop waiting, until the host sends something.
      const uint32_t printStarted = millis();
      Serial.printf("APDS9960_FIFO t=%lu level=%u ovf=%u cal=%u U=%u D=%u L=%u R=%u UD=%.1f LR=%.1f\n",
                    (unsigned long)readTime, gestureFifoLevel,
                    (gestureStatusRegister >> 1) & 0x01,
                    gestureClassifier.calibrated(), gestureRawUp, gestureRawDown,
                    gestureRawLeft, gestureRawRight,
                    gestureUdRatio, gestureLrRatio);
      if (millis() - printStarted > 50)
        Serial.setTxTimeoutMs(0);
    }
    ++byteIndex;
  }
}

// Large swipe counters, laid out as a cross, to be readable underwater.
void drawGestureTest(const char *direction, const char *symbol)
{
  if (!compositeSprite || !mapScreen)
    return;

  const int16_t width = compositeSprite->width();
  const int16_t height = compositeSprite->height();
  const int16_t centre = width / 2;
  // Two "L:999" counters side by side, at 6 pixels per character per size step
  const uint8_t size = width / 60;
  const int16_t rowHeight = 8 * size + 20;
  const int16_t top = (height - 3 * rowHeight) / 2 + 30;

  compositeSprite->fillSprite(TFT_BLACK);
  compositeSprite->unloadFont();
  compositeSprite->setTextDatum(TC_DATUM);
  compositeSprite->setTextSize(5);
  compositeSprite->setTextColor(TFT_WHITE);
  compositeSprite->drawString(direction, centre, 10);

  compositeSprite->setTextSize(3);
  compositeSprite->setTextDatum(BC_DATUM);
  compositeSprite->drawString(gestureLongRange ? "100mA" : "50mA", centre, height - 8);
  compositeSprite->setTextDatum(TC_DATUM);

  compositeSprite->setTextSize(size);
  auto counter = [&](const char *name, uint32_t count, int16_t x, int16_t y)
  {
    char text[12];
    snprintf(text, sizeof(text), "%c:%lu", name[0], (unsigned long)count);
    // The last swipe's counter is highlighted while it is being shown
    compositeSprite->setTextColor(strcmp(direction, name) == 0 ? TFT_GREEN : TFT_YELLOW);
    compositeSprite->drawString(text, x, y);
  };
  counter("UP", gestureUpCount, centre, top);
  counter("LEFT", gestureLeftCount, width / 4, top + rowHeight);
  counter("RIGHT", gestureRightCount, 3 * width / 4, top + rowHeight);
  counter("DOWN", gestureDownCount, centre, top + 2 * rowHeight);

  compositeSprite->setTextDatum(TL_DATUM);
  compositeSprite->setTextSize(1);
  compositeSprite->loadFont(NotoSansBold36);
  mapScreen->copyCompositeSpriteToDisplay();
}

// "APDS gain driveMA boost% pulseUs pulses scale quietSamples" over USB serial,
// used by tools/apds9960_gesture_sweep.py. Lasts until reboot.
void applyGestureSettings(const char *command)
{
  int gain, drive, boost, length, pulses, quiet;
  float scale;
  if (sscanf(command, "APDS %d %d %d %d %d %f %d", &gain, &drive, &boost,
             &length, &pulses, &scale, &quiet) != 7)
    return;

  // Index in each list is the register code
  auto code = [](int value, int a, int b, int c, int d)
  { return value == a ? 0 : value == b ? 1 : value == c ? 2 : value == d ? 3 : -1; };
  const int gainCode = code(gain, 1, 2, 4, 8);
  const int driveCode = code(drive, 100, 50, 25, 12);
  const int boostCode = code(boost, 100, 150, 200, 300);
  const int lengthCode = code(length, 4, 8, 16, 32);
  bool ok = gainCode >= 0 && driveCode >= 0 && boostCode >= 0 && lengthCode >= 0 &&
            pulses >= 1 && pulses <= 64 && scale > 0 && quiet > 0;
  if (ok)
  {
    Adafruit_ColourSensor.setLED(APDS9960_LEDDRIVE_12MA, (apds9960LedBoost_t)boostCode);
    ok = writeAPDS9960Register(0xA3, (gainCode << 5) | (driveCode << 3)) &&
         writeAPDS9960Register(0xA6, (lengthCode << 6) | (pulses - 1)) &&
         writeAPDS9960Register(0xAB, 0x05); // clear FIFO, stay in gesture mode
    gestureClassifier.configure(scale, quiet);
  }
  Serial.printf("APDS9960_CONFIG ok=%u %s\n", ok, command + 5);
}

void readGestureCommands()
{
  static char line[64];
  static size_t length = 0;
  while (Serial.available())
  {
    const char c = Serial.read();
    Serial.setTxTimeoutMs(100); // a host is listening again
    if (c == '\n')
    {
      line[length] = '\0';
      length = 0;
      applyGestureSettings(line);
    }
    else if (length < sizeof(line) - 1)
      line[length++] = c;
  }
}

void readGestureSensor(uint32_t now)
{
  if (!testGestureSensor || !colourStatus)
    return;

  readGestureCommands();

  if (!gesturePanelInitialised)
  {
    gesturePanelInitialised = true;
    gesturePanelDirty = true;
  }

  if (gestureIsDisplayed && (int32_t)(now - gestureDisplayUntil) >= 0)
  {
    gestureIsDisplayed = false;
    currentGestureDirection = "WAITING";
    currentGestureSymbol = "-";
    gesturePanelDirty = true;
  }

  if ((int32_t)(now - nextGesturePollTime) < 0)
    return;
  nextGesturePollTime = now + timeBetweenGesturePolls;

  readRawGestureFifo();

  // A redraw takes long enough to nearly fill the FIFO, so start it just after
  // emptying the FIFO.
  if (gesturePanelDirty)
  {
    gesturePanelDirty = false;
    drawGestureTest(currentGestureDirection, currentGestureSymbol);
  }
}

#ifdef COMPILE_TOF

void initToFSensor()
{

  VL53L4CX_Error error = VL53L4CX_ERROR_NONE;

  if (I2CDeviceAvailable(VL53L4CX_DEFAULT_DEVICE_ADDRESS >> 1, &DEV_I2C)) 
  {
    DEV_I2C->begin();
    sensor_vl53l4cx_sat.setI2cDevice(DEV_I2C);
    sensor_vl53l4cx_sat.setXShutPin(XSHUT_PIN);

    // Configure VL53L4CX satellite component.
    sensor_vl53l4cx_sat.begin();
    
    // Switch off VL53L4CX satellite component.
    sensor_vl53l4cx_sat.VL53L4CX_Off();

    //Initialize VL53L4CX satellite component.
    error = sensor_vl53l4cx_sat.InitSensor(VL53L4CX_DEFAULT_DEVICE_ADDRESS);

    if (error != VL53L4CX_ERROR_NONE)
    {
      USB_SERIAL_PRINT("Error Initializing Sensor: ");
      USB_SERIAL_PRINTLN(error);
    }
    else
    {
      error = sensor_vl53l4cx_sat.VL53L4CX_SetDistanceMode(VL53L4CX_DISTANCEMODE_LONG);

      if (error != VL53L4CX_ERROR_NONE)
      {
        USB_SERIAL_PRINT("Error Initializing Distance Mode: ");
        USB_SERIAL_PRINTLN(error);
      }
      else
      {
        // Start Measurements
        sensor_vl53l4cx_sat.VL53L4CX_StartMeasurement();

        tofStatus = true;
      }
    }
  }
}

/* VL53L4CX_RangeStatusCode --------------------------------------------------*/
String VL53L4CX_RangeStatusCode(uint8_t status)
{
  switch (status)
  {
    case VL53L4CX_RANGESTATUS_RANGE_VALID:
      return "VL53L4CX_RANGESTATUS_RANGE_VALID";
    case VL53L4CX_RANGESTATUS_SIGMA_FAIL:
      return "VL53L4CX_RANGESTATUS_SIGMA_FAIL";
    case VL53L4CX_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED:
      return "VL53L4CX_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED";
    case VL53L4CX_RANGESTATUS_OUTOFBOUNDS_FAIL:
      return "VL53L4CX_RANGESTATUS_OUTOFBOUNDS_FAIL";
    case VL53L4CX_RANGESTATUS_HARDWARE_FAIL:
      return "VL53L4CX_RANGESTATUS_HARDWARE_FAIL";
    case VL53L4CX_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL:
      return "VL53L4CX_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL";
    case VL53L4CX_RANGESTATUS_WRAP_TARGET_FAIL:
      return "VL53L4CX_RANGESTATUS_WRAP_TARGET_FAIL";
    case VL53L4CX_RANGESTATUS_PROCESSING_FAIL:
      return "VL53L4CX_RANGESTATUS_PROCESSING_FAIL";
    case VL53L4CX_RANGESTATUS_XTALK_SIGNAL_FAIL:
      return "VL53L4CX_RANGESTATUS_XTALK_SIGNAL_FAIL";
    case VL53L4CX_RANGESTATUS_SYNCRONISATION_INT:
      return "VL53L4CX_RANGESTATUS_SYNCRONISATION_INT";
    case VL53L4CX_RANGESTATUS_RANGE_VALID_MERGED_PULSE:
      return "VL53L4CX_RANGESTATUS_RANGE_VALID_MERGED_PULSE";
    case VL53L4CX_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL:
      return "VL53L4CX_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL";
    case VL53L4CX_RANGESTATUS_MIN_RANGE_FAIL:
      return "VL53L4CX_RANGESTATUS_MIN_RANGE_FAIL";
    case VL53L4CX_RANGESTATUS_RANGE_INVALID:
      return "VL53L4CX_RANGESTATUS_RANGE_INVALID";
    case VL53L4CX_RANGESTATUS_NONE:
      return "VL53L4CX_RANGESTATUS_NONE";
    default:
      return ("UNKNOWN STATUS: " + String(status));
  }
}

void acquireLidarDistanceReading()
{
  if (!tofStatus)
  {
    mapScreen->setLidarDistance(-1.0);
    return;
  }

  float maxDistance = 0.0;

  VL53L4CX_Error status = sensor_vl53l4cx_sat.VL53L4CX_GetMeasurementDataReady(&newLidarDataReady);

  USB_SERIAL_PRINTF("GetMeasurementDataReady Status: %s\n",VL53L4CX_RangeStatusCode(status).c_str());

  if (!newLidarDataReady)
  {
    USB_SERIAL_PRINTF("Data Not Ready, returning\n");
    return;
  }
  else
  {
    USB_SERIAL_PRINTF("Data Ready, extract objects\n");
  }

  VL53L4CX_MultiRangingData_t MultiRangingData;
  VL53L4CX_MultiRangingData_t *pMultiRangingData = &MultiRangingData;

  if (!status)
  {
    status = sensor_vl53l4cx_sat.VL53L4CX_GetMultiRangingData(pMultiRangingData);

    USB_SERIAL_PRINTF("GetMultiRangingData Status: %s\n",VL53L4CX_RangeStatusCode(status).c_str());

    int no_of_object_found = pMultiRangingData->NumberOfObjectsFound;

    USB_SERIAL_PRINTF("VL53L4CX Satellite: Count=%d, #Objs=%1d \n", pMultiRangingData->StreamCount, no_of_object_found);
      
    maxDistance = -0.5;
    for (int j = 0; j < no_of_object_found; j++) 
    {
      if (pMultiRangingData->RangeData[j].RangeMilliMeter > maxDistance)
        maxDistance = ((float)pMultiRangingData->RangeData[j].RangeMilliMeter)/1000.0;

      if (j != 0) 
        USB_SERIAL_PRINT("\r\n                               ");

      USB_SERIAL_PRINT("status=");
      USB_SERIAL_PRINT(pMultiRangingData->RangeData[j].RangeStatus);
      USB_SERIAL_PRINT(", D=");
      USB_SERIAL_PRINT(pMultiRangingData->RangeData[j].RangeMilliMeter);
      USB_SERIAL_PRINT("mm");
      USB_SERIAL_PRINT(", Signal=");
      USB_SERIAL_PRINT((float)pMultiRangingData->RangeData[j].SignalRateRtnMegaCps / 65536.0);
      USB_SERIAL_PRINT(" Mcps, Ambient=");
      USB_SERIAL_PRINT((float)pMultiRangingData->RangeData[j].AmbientRateRtnMegaCps / 65536.0);
      USB_SERIAL_PRINT(" Mcps, ");
      USB_SERIAL_PRINT(VL53L4CX_RangeStatusCode(pMultiRangingData->RangeData[j].RangeStatus));
    }
  }

  if (status == 0)
  {
    status = sensor_vl53l4cx_sat.VL53L4CX_ClearInterruptAndStartMeasurement();
    USB_SERIAL_PRINTF("VL53L4CX_ClearInterruptAndStartMeasurement Status: %s\n",VL53L4CX_RangeStatusCode(status).c_str());
  }

  mapScreen->setLidarDistance(maxDistance);

  newLidarDataReady = 0;
}

#endif

/* I2CDeviceAvailable --------------------------------------------------------*/
bool I2CDeviceAvailable(uint8_t address, TwoWire **wire)
{
  byte error = 1;
  bool available = false;

  // Check if device is available at the expected address
  Wire.begin();
  Wire.beginTransmission(address);
  error = Wire.endTransmission();

  if (error == 0) {
    *wire = &Wire;
    available = true;

    Serial.print("  I2c Device Found at Address 0x");
    Serial.print(address, HEX); Serial.println(" on Wire");
  }
  Wire.end();

  return available;
}

// The AHT20 takes ~80 ms to measure. The library waits for it, which stops the
// loop long enough to overflow the gesture FIFO, so start the measurement on one
// pass and collect the result on a later one.
void readHumiditySensor()
{
  constexpr uint8_t AHT_ADDRESS = 0x38;
  constexpr uint32_t CONVERSION_MS = 80;
  constexpr uint32_t TIMEOUT_MS = 200;
  static bool measuring = false;
  static uint32_t started = 0;

  const uint32_t now = millis();

  if (!measuring || !ahtStatus)
  {
    measuring = false;
    if (now <= nextReadHumiditySensorTime)
      return;
    nextReadHumiditySensorTime = now + timeBetweenHumidityReads;

    if (ahtStatus)
    {
      DEV_I2C->beginTransmission(AHT_ADDRESS);
      DEV_I2C->write(0xAC); // trigger measurement
      DEV_I2C->write(0x33);
      DEV_I2C->write(0x00);
      if (DEV_I2C->endTransmission() == 0)
      {
        measuring = true;
        started = now;
        return;
      }
    }
    mapScreen->setHumidityTemp(-1.0, -1.0);
    return;
  }

  if (now - started < CONVERSION_MS)
    return;

  // Status byte, then 20 bits of humidity and 20 bits of temperature
  uint8_t data[6] = {};
  bool ready = DEV_I2C->requestFrom(AHT_ADDRESS, (uint8_t)6) == 6;
  if (ready)
  {
    for (uint8_t &value : data)
      value = DEV_I2C->read();
    ready = !(data[0] & 0x80); // busy bit
  }

  if (!ready)
  {
    if (now - started < TIMEOUT_MS)
      return;
    measuring = false;
    mapScreen->setHumidityTemp(-1.0, -1.0);
    return;
  }

  measuring = false;
  const uint32_t rawHumidity = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | (data[3] >> 4);
  const uint32_t rawTemperature = ((uint32_t)(data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];
  const float humidity = rawHumidity * 100.0f / 0x100000;
  const float temperature = rawTemperature * 200.0f / 0x100000 - 50.0f;
  USB_SERIAL_PRINTF("AHT20 humidity=%.1f temperature=%.1f\n", humidity, temperature);
  mapScreen->setHumidityTemp(humidity, temperature);
}

void readSensors()
{
  uint32_t now = millis();

  readGestureSensor(now);

  readHumiditySensor();

  if (testColourSensor && now > nextLightReadTime)
  {
    if (colourStatus)
    {
      if (Adafruit_ColourSensor.colorDataReady())
      {
        Adafruit_ColourSensor.getColorData(&red_light, &green_light, &blue_light, &clear_light);
        currentLightLevel = clear_light;
        // Machine-readable calibration stream. This deliberately bypasses
        // USB_SERIAL_PRINTF because diagnostic logging is normally disabled.
        Serial.printf("APDS9960_RAW R=%u G=%u B=%u C=%u\n",
                      red_light, green_light, blue_light, clear_light);
      }
    }
    else
    {
      red_light=green_light=blue_light=clear_light=0;
    }

    nextLightReadTime = now + readLightTimeWait;
    uint8_t displayRed = 0, displayGreen = 0, displayBlue = 0;
    calibrateAPDS9960Colour(red_light, green_light, blue_light, clear_light,
                           displayRed, displayGreen, displayBlue);
    mapScreen->setLight(displayRed, displayGreen, displayBlue,
                        normaliseAPDS9960Clear(clear_light), clear_light);
  }
}

#endif
