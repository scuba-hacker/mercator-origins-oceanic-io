#ifdef BUILD_INCLUDE_MAIN_DISPLAY_CODE

// Non-blocking pacing for the track/trace tests. loop() must not stall in
// delay() here, since that also throttles httpQueue processing (the on-screen
// web buttons) down to the same rate.
static uint32_t nextTraceStepTime = 0;
static uint32_t nextTrackStepTime = 0;

void setScreenBrightness(uint16_t brightness)
{
  if (currentBrightnessSet != brightness)
  {
    amoled.setBrightness(brightness);
    currentBrightnessSet = brightness;
  }
}

// 20 second raw-GPIO view of the two housing buttons, gated by doStartupButtonTest.
// Reads the pins directly - no Button objects, no debounce, no handlers - so what
// is shown is the electrical truth at the GPIO. Runs before p_primaryButton/
// p_secondButton are even assigned, which is fine because it never touches them.
void startupButtonTestScreen()
{
  // Self-contained pin config so the result cannot depend on construction order.
  // Switches close to GND, so LOW = pressed.
  pinMode(BUTTON_TOP_GPIO, INPUT_PULLUP);
  pinMode(BUTTON_SIDE_GPIO, INPUT_PULLUP);
  delay(10);

  bool topPressed  = (digitalRead(BUTTON_TOP_GPIO) == LOW);
  bool sidePressed = (digitalRead(BUTTON_SIDE_GPIO) == LOW);
  uint32_t topPressCount = 0, sidePressCount = 0;

  const uint32_t end = millis() + 20000;
  int lastSecsLeft = -1;
  bool redraw = true;

  USB_SERIAL.println("BTN TEST: start (20s)"); USB_SERIAL_FLUSH_IF_CONNECTED();

  while (millis() < end)
  {
    const uint32_t now = millis();

    const bool topNow  = (digitalRead(BUTTON_TOP_GPIO) == LOW);
    const bool sideNow = (digitalRead(BUTTON_SIDE_GPIO) == LOW);

    if (topNow != topPressed)
    {
      if (topNow)
        topPressCount++;
      topPressed = topNow;
      USB_SERIAL.printf("BTN TEST t=%lu TOP %s presses=%lu\n", (unsigned long)now,
                        topNow ? "DOWN" : "up", (unsigned long)topPressCount);
      USB_SERIAL_FLUSH_IF_CONNECTED();
      redraw = true;
    }

    if (sideNow != sidePressed)
    {
      if (sideNow)
        sidePressCount++;
      sidePressed = sideNow;
      USB_SERIAL.printf("BTN TEST t=%lu SIDE %s presses=%lu\n", (unsigned long)now,
                        sideNow ? "DOWN" : "up", (unsigned long)sidePressCount);
      USB_SERIAL_FLUSH_IF_CONNECTED();
      redraw = true;
    }

    const int secsLeft = (int)((end - now + 999) / 1000);
    if (secsLeft != lastSecsLeft)
    {
      lastSecsLeft = secsLeft;
      redraw = true;
    }

    if (redraw)
    {
      redraw = false;
      compositeSprite->fillSprite(TFT_YELLOW);
      compositeSprite->setTextColor(TFT_BLUE);
      resetCompositeSpriteCursor();
      compositeSprite->printf("BUTTON TEST %d\n\n", lastSecsLeft);

      compositeSprite->setTextColor(topPressed ? TFT_RED : TFT_BLUE);
      compositeSprite->printf("TOP  %s\n", topPressed ? "PRESSED" : "----");
      compositeSprite->setTextColor(sidePressed ? TFT_RED : TFT_BLUE);
      compositeSprite->printf("SIDE %s\n", sidePressed ? "PRESSED" : "----");

      compositeSprite->setTextColor(TFT_RED);
      compositeSprite->printf("%s\n", (topPressed && sidePressed) ? "BOTH PRESSED" : "");

      compositeSprite->setTextColor(TFT_BLUE);
      compositeSprite->printf("\nTOP  count %lu\nSIDE count %lu\n",
                              (unsigned long)topPressCount,
                              (unsigned long)sidePressCount);
      mapScreen->copyCompositeSpriteToDisplay();
    }

    delay(5);   // ~200Hz sampling - fast enough to expose contact chatter
  }

  USB_SERIAL.printf("BTN TEST: end. TOP presses=%lu SIDE presses=%lu\n",
                    (unsigned long)topPressCount, (unsigned long)sidePressCount);
  USB_SERIAL_FLUSH_IF_CONNECTED();

  // A button still held here would be seen as a fresh press by the handlers that
  // run next - at the green screen a short side press deep sleeps the unit. Hold
  // the exit until everything is released.
  if (digitalRead(BUTTON_TOP_GPIO) == LOW || digitalRead(BUTTON_SIDE_GPIO) == LOW)
  {
    compositeSprite->fillSprite(TFT_YELLOW);
    compositeSprite->setTextColor(TFT_BLUE);
    resetCompositeSpriteCursor();
    compositeSprite->println("Test over\nRELEASE BUTTONS");
    mapScreen->copyCompositeSpriteToDisplay();

    while (digitalRead(BUTTON_TOP_GPIO) == LOW || digitalRead(BUTTON_SIDE_GPIO) == LOW)
      delay(20);

    delay(50);  // let the contacts settle before normal button handling resumes
  }
}

void startupScreen()
{
  if (!compositeSprite)
    return;

  // On a dive there is no serial cable and no way to read the boot log, so the
  // startup screen is the only place the diver can see that the last run ended
  // badly. A normal boot keeps the familiar brief yellow screen; an unexpected
  // reset turns it red and holds it long enough to read through a mask.
  const bool abnormal = bootWasAbnormal();

  // Black on orange rather than white - far more readable through a mask.
  compositeSprite->fillSprite(abnormal ? TFT_ORANGE : TFT_YELLOW);
  compositeSprite->setTextColor(abnormal ? TFT_BLACK : TFT_BLUE);
  resetCompositeSpriteCursor();

  compositeSprite->printf(abnormal ? "UNEXPECTED RESTART\n" : "Initialising Sensors...\n");
  compositeSprite->printf("boot %u: %s\n", (unsigned)bootCount, resetReasonShort(bootResetReason));

  if (bootPrevUptimeValid)
    compositeSprite->printf("ran %.1fs before\n", bootPrevUptimeMs / 1000.0);

  if (bootI2CWasStuck)
    compositeSprite->printf("I2C STUCK - recovered\n");

  if (simulateAbnormalBoot)
    compositeSprite->printf("** SIMULATED **\n");

  mapScreen->copyCompositeSpriteToDisplay();
  delay(abnormal ? 4000 : 1000);

  if (doStartupButtonTest)
    startupButtonTestScreen();
}

void writePowerStatsToCompositeSprite()
{
  PowersSY6970& power = static_cast<PowersSY6970&>(amoled.SY);

  uint16_t vBattVoltage = power.getBattVoltage();
  uint16_t vSystemVoltage = power.getSystemVoltage();
  uint16_t vBusVoltage = power.getVbusVoltage();
  uint16_t constcurr = power.getChargerConstantCurr();
  uint16_t tarvolts = power.getChargeTargetVoltage();

  int limited = 0;
  uint16_t inputLimitI2C = 0;
  int autoDetect = 0;
  
  compositeSprite->printf("Batt = %hu mV\n",vBattVoltage);
  compositeSprite->printf("%s\n", power.getChargeStatusString());
  compositeSprite->printf("%s\n", power.getBusStatusString());
  compositeSprite->printf("Bus V = %hu mV\n",vBusVoltage);
  compositeSprite->printf("Sys V = %hu mV\n",vSystemVoltage);

  compositeSprite->printf("Const Curr = %hu mA\n",constcurr);
  compositeSprite->printf("Tar Volts = %hu mV\n",tarvolts);
}

void recoveryScreen()
{
  if (compositeSprite)
  {
    compositeSprite->fillSprite(TFT_DARKGREEN);
    compositeSprite->setTextColor(TFT_WHITE);
    resetCompositeSpriteCursor();
    compositeSprite->printf("Press Top Button\nfor Recovery OTA\n\n");
    writePowerStatsToCompositeSprite();
    mapScreen->copyCompositeSpriteToDisplay();
/*
    PowersSY6970& power = static_cast<PowersSY6970&>(amoled);

//    power.setChargerConstantCurr(1024); // was 1024
//    power.disableCurrentLimitPin();
//    power.setAutoChargerTypeDetectionEnabled(false);
//    power.setCurrentInputLimit(1500);  // was 1500

    uint16_t vBattVoltage = power.getBattVoltage();
    uint16_t vSystemVoltage = power.getSystemVoltage();
    uint16_t vBusVoltage = power.getVbusVoltage();
    uint16_t constcurr = power.getChargerConstantCurr();
    uint16_t tarvolts = power.getChargeTargetVoltage();

    int limited = 0;
    uint16_t inputLimitI2C = 0;
    int autoDetect = 0;
//    int limited = power.isEnableCurrentLimitPin();
//    uint16_t inputLimitI2C = power.getCurrentInputLimit();
//    int autoDetect = power.getAutoChargeDetectionEnabled();
    
    compositeSprite->printf("Batt = %hu mV\n",vBattVoltage);
    compositeSprite->printf("Charge = %s\n", power.getChargeStatusString());
    compositeSprite->printf("Bus = %s\n", power.getBusStatusString());
    compositeSprite->printf("Bus V = %hu mV\n",vBusVoltage);
    compositeSprite->printf("Sys V = %hu mV\n",vSystemVoltage);

    compositeSprite->printf("Const Curr = %hu mA\n",constcurr);
    compositeSprite->printf("Tar Volts = %hu mV\n",tarvolts);
    compositeSprite->printf("Limited Pin = %i\n",limited);
    compositeSprite->printf("Input Limit = %hu\n",inputLimitI2C);
    compositeSprite->printf("AutoDetect = %i\n",autoDetect);
    
    mapScreen->copyCompositeSpriteToDisplay();
    */
  }

  const uint32_t end = millis() + 3000;
  while (end > millis())
  {
    checkGoProButtons();
    delay(20);
  }

  if (doInitialSerialReceiveEchoTest)
  {
    compositeSprite->fillSprite(TFT_BLUE);
    mapScreen->copyCompositeSpriteToDisplay();

    while(true)
    {
      if (Serial1.available())
      {
          char r = Serial1.read();
          Serial1.write(r);
          compositeSprite->println(r);
          mapScreen->copyCompositeSpriteToDisplay();
      }
    }
  }

  if (doInitialSerialTransmitTest)
  {
    compositeSprite->fillSprite(TFT_ORANGE);
    mapScreen->copyCompositeSpriteToDisplay();
 // test transmit from oceanic to reef
    const char start_char = '!';
    const char end_char = '_';
    char j=start_char;
    for (int i=0;i<10000000; i++)
    {
      Serial1.write(j);
      j++;
      if (j>end_char)
      {
        j=start_char;
      }
//      delay(5);
    }
  }

}

void waitingForMakoESPNowScreen()
{
  compositeSprite->fillSprite(espScanBackColour);
  resetCompositeSpriteCursor();
  compositeSprite->setTextColor(espScanForeColour,espScanBackColour);
  compositeSprite->println("ESP Now Initialised\nAwait Mako ESP Now Message\n");
  writePowerStatsToCompositeSprite();
  mapScreen->copyCompositeSpriteToDisplay();
}

void awaitingFirstFixScreen(int msgsReceived)
{
  compositeSprite->setTextColor(TFT_YELLOW,espScanBackColour);
  compositeSprite->fillSprite(espScanBackColour);
  compositeSprite->setTextWrap(false,true);
  compositeSprite->printf("\nAwaiting first fix\nNo Fix messages received: %d\n",msgsReceived);
  mapScreen->copyCompositeSpriteToDisplay();
}

void resetMap()
{
  mapScreen->drawDiverOnBestFeaturesMapAtCurrentZoom(latitude, longitude, heading);
}

void testMapDisplay()
{
  double latitude = 51.4605855;    // lightning boat
  double longitude = -0.54890166666666; 
  double heading = 0.0;
  mapScreen->drawDiverOnBestFeaturesMapAtCurrentZoom(latitude,longitude,heading);
}


void executeTests(bool refreshMap)
{
  if (diveTrackTest)
  {
    if (millis() >= nextTrackStepTime)
    {
      nextTrackStepTime = millis() + diveTraceTrackStepPause;
      mapScreen->drawDiverOnBestFeaturesMapAtCurrentZoom(diveTrack[trackIndex]._la,diveTrack[trackIndex]._lo,diveTrack[trackIndex]._h + (correctForReversedCompassTrackTest ? 180 : 0));
      cycleTrackIndex();
    }
  }

  if (diveTraceTest)
  {
    if (latitudeDelta != 0 || longitudeDelta != 0)
    {
      if (millis() >= nextTraceStepTime)
      {
        nextTraceStepTime = millis() + diveTraceTrackStepPause;
        latitude+=latitudeDelta;
        longitude+=longitudeDelta;
        mapScreen->drawDiverOnBestFeaturesMapAtCurrentZoom(latitude,longitude,0.0);
      }
    }
    else if (refreshMap)
    {
      mapScreen->drawDiverOnBestFeaturesMapAtCurrentZoom(latitude,longitude,0.0);
    }
  }
}

void cycleTrackIndex()
{
  trackIndex = (trackIndex + 1) % trackLength;
}

void placePinTest()
{
  const double depth = 0.0;

  if (diveTrackTest)
  {
    mapScreen->placePin(diveTrack[trackIndex]._la,diveTrack[trackIndex]._lo,diveTrack[trackIndex]._h, depth);
  }

  if (diveTraceTest)
  {
    mapScreen->placePin(latitude,longitude,heading, depth);
  }
}

#endif
