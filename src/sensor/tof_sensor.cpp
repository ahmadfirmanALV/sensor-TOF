#include "sensor/tof_sensor.h"
#include "config.h"
#include "wdt/wdt_service.h"
#include <Wire.h>
#include <VL53L1X.h>
#include <Preferences.h>

struct SensorState {
  uint16_t samples[3] = {0, 0, 0};
  uint8_t sampleCount = 0;
  uint8_t nextSample = 0;
  uint8_t enterCount = 0;
  uint8_t clearCount = 0;
  uint8_t timeoutCount = 0;
  uint16_t lastRangeMm = 0;
  bool lastRangeWasTimeout = false;
  bool active = false;
  bool online = false;
  uint32_t retryAt = 0;
};

static VL53L1X sensorA;
static VL53L1X sensorB;
static SensorState stateA;
static SensorState stateB;
static bool i2cBusReady = false;
static Preferences tofPrefs;
static portMUX_TYPE thresholdMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool pendingFilterReset = false;

static ToFThresholdConfig thresholdConfig = {
    0,
    SENSOR_A_TRIGGER_MM,
    SENSOR_A_RELEASE_MM,
    0,
    SENSOR_B_TRIGGER_MM,
    SENSOR_B_RELEASE_MM,
    false,
};

static bool isValidBaseline(uint16_t baselineMm) {
  return baselineMm >= MIN_BASELINE_MM && baselineMm <= MAX_BASELINE_MM;
}

static void computeThresholds(uint16_t baselineMm, uint16_t &triggerMm,
                              uint16_t &releaseMm) {
  uint16_t triggerMargin = baselineMm / 4;
  if (triggerMargin < MIN_TRIGGER_MARGIN_MM) {
    triggerMargin = MIN_TRIGGER_MARGIN_MM;
  } else if (triggerMargin > MAX_TRIGGER_MARGIN_MM) {
    triggerMargin = MAX_TRIGGER_MARGIN_MM;
  }

  uint16_t releaseMargin = baselineMm / 8;
  if (releaseMargin < MIN_RELEASE_MARGIN_MM) {
    releaseMargin = MIN_RELEASE_MARGIN_MM;
  } else if (releaseMargin > MAX_RELEASE_MARGIN_MM) {
    releaseMargin = MAX_RELEASE_MARGIN_MM;
  }

  triggerMm = (baselineMm > triggerMargin) ? (baselineMm - triggerMargin) : 0;
  releaseMm = (baselineMm > releaseMargin) ? (baselineMm - releaseMargin) : 0;
}

static void applyBaselineInternal(uint16_t baselineAMm, uint16_t baselineBMm,
                                  bool saveToNvs) {
  uint16_t trigA = SENSOR_A_TRIGGER_MM;
  uint16_t relA = SENSOR_A_RELEASE_MM;
  uint16_t trigB = SENSOR_B_TRIGGER_MM;
  uint16_t relB = SENSOR_B_RELEASE_MM;

  computeThresholds(baselineAMm, trigA, relA);
  computeThresholds(baselineBMm, trigB, relB);

  portENTER_CRITICAL(&thresholdMux);
  thresholdConfig.baselineA = baselineAMm;
  thresholdConfig.triggerA = trigA;
  thresholdConfig.releaseA = relA;
  thresholdConfig.baselineB = baselineBMm;
  thresholdConfig.triggerB = trigB;
  thresholdConfig.releaseB = relB;
  thresholdConfig.calibrated = true;
  pendingFilterReset = true;
  portEXIT_CRITICAL(&thresholdMux);

  if (saveToNvs) {
    tofPrefs.putUShort("baseA", baselineAMm);
    tofPrefs.putUShort("baseB", baselineBMm);
  }
}

static void loadToFCalibration() {
  if (!tofPrefs.begin("tofcfg", false)) {
    logLine("[ToF NVS] Gagal membuka namespace 'tofcfg'; gunakan default.");
    return;
  }

  const uint16_t savedA = tofPrefs.getUShort("baseA", 0);
  const uint16_t savedB = tofPrefs.getUShort("baseB", 0);

  if (isValidBaseline(savedA) && isValidBaseline(savedB)) {
    applyBaselineInternal(savedA, savedB, false);
    const ToFThresholdConfig cfg = getToFThresholdConfig();
    logLine("[ToF NVS] Kalibrasi dipulihkan | A: base=%umm (trig<=%u, rel>=%u) | B: base=%umm (trig<=%u, rel>=%u)",
            static_cast<unsigned int>(cfg.baselineA),
            static_cast<unsigned int>(cfg.triggerA),
            static_cast<unsigned int>(cfg.releaseA),
            static_cast<unsigned int>(cfg.baselineB),
            static_cast<unsigned int>(cfg.triggerB),
            static_cast<unsigned int>(cfg.releaseB));
  } else {
    logLine("[ToF NVS] Belum dikalibrasi; gunakan default A/B trig<=%umm, rel>=%umm (ketik S untuk kalibrasi)",
            static_cast<unsigned int>(SENSOR_A_TRIGGER_MM),
            static_cast<unsigned int>(SENSOR_A_RELEASE_MM));
  }
}

bool setToFInitialLength(uint16_t baselineAMm, uint16_t baselineBMm) {
  if (!isValidBaseline(baselineAMm) || !isValidBaseline(baselineBMm)) {
    logLine("[KALIBRASI] Gagal: jarak awal harus di antara %u-%u mm (A=%u, B=%u)",
            static_cast<unsigned int>(MIN_BASELINE_MM),
            static_cast<unsigned int>(MAX_BASELINE_MM),
            static_cast<unsigned int>(baselineAMm),
            static_cast<unsigned int>(baselineBMm));
    return false;
  }

  applyBaselineInternal(baselineAMm, baselineBMm, true);
  const ToFThresholdConfig cfg = getToFThresholdConfig();
  logLine("[KALIBRASI] Berhasil disimpan ke NVS!");
  logLine("  Sensor A: Baseline=%umm | Trigger<=%umm | Release>=%umm",
          static_cast<unsigned int>(cfg.baselineA),
          static_cast<unsigned int>(cfg.triggerA),
          static_cast<unsigned int>(cfg.releaseA));
  logLine("  Sensor B: Baseline=%umm | Trigger<=%umm | Release>=%umm",
          static_cast<unsigned int>(cfg.baselineB),
          static_cast<unsigned int>(cfg.triggerB),
          static_cast<unsigned int>(cfg.releaseB));
  return true;
}

void resetToFCalibrationFilter() {
  portENTER_CRITICAL(&thresholdMux);
  pendingFilterReset = true;
  portEXIT_CRITICAL(&thresholdMux);
}

ToFThresholdConfig getToFThresholdConfig() {
  ToFThresholdConfig copy;
  portENTER_CRITICAL(&thresholdMux);
  copy = thresholdConfig;
  portEXIT_CRITICAL(&thresholdMux);
  return copy;
}

static bool timeReached(uint32_t now, uint32_t target) {
  return static_cast<int32_t>(now - target) >= 0;
}

static uint16_t medianOfThree(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) {
    const uint16_t tmp = a;
    a = b;
    b = tmp;
  }
  if (b > c) {
    const uint16_t tmp = b;
    b = c;
    c = tmp;
  }
  if (a > b) {
    b = a;
  }
  return b;
}

static uint16_t filteredRange(const SensorState &sensor) {
  if (sensor.sampleCount == 0) {
    return UINT16_MAX;
  }
  if (sensor.sampleCount == 1) {
    return sensor.samples[0];
  }
  if (sensor.sampleCount == 2) {
    return static_cast<uint16_t>((static_cast<uint32_t>(sensor.samples[0]) +
                                  sensor.samples[1]) / 2);
  }
  return medianOfThree(sensor.samples[0], sensor.samples[1], sensor.samples[2]);
}

static void resetFilter(SensorState &state) {
  state.sampleCount = 0;
  state.nextSample = 0;
  state.enterCount = 0;
  state.clearCount = 0;
  state.active = false;
}

static void addMeasurement(SensorState &state, uint16_t rangeMm, bool timedOut,
                           uint16_t triggerMm, uint16_t releaseMm) {
  state.lastRangeMm = rangeMm;
  state.lastRangeWasTimeout = timedOut;

  if (timedOut) {
    if (state.timeoutCount < UINT8_MAX) {
      ++state.timeoutCount;
    }
    if (state.timeoutCount >= TIMEOUTS_BEFORE_REINIT) {
      state.online = false;
      state.retryAt = millis() + SENSOR_RETRY_MS;
      resetFilter(state);
    }
    return;
  }

  state.timeoutCount = 0;
  state.online = true;

  const uint16_t filteredInput =
      (rangeMm > 0 && rangeMm <= MAX_REASONABLE_RANGE_MM) ? rangeMm : UINT16_MAX;
  state.samples[state.nextSample] = filteredInput;
  state.nextSample = static_cast<uint8_t>((state.nextSample + 1) % 3);
  if (state.sampleCount < 3) {
    ++state.sampleCount;
  }

  const uint16_t range = filteredRange(state);
  if (!state.active) {
    state.clearCount = 0;
    if (range <= triggerMm) {
      if (state.enterCount < ENTER_CONFIRM_SAMPLES) {
        ++state.enterCount;
      }
      if (state.enterCount >= ENTER_CONFIRM_SAMPLES) {
        state.active = true;
        state.enterCount = 0;
      }
    } else {
      state.enterCount = 0;
    }
  } else {
    state.enterCount = 0;
    if (range >= releaseMm) {
      if (state.clearCount < CLEAR_CONFIRM_SAMPLES) {
        ++state.clearCount;
      }
      if (state.clearCount >= CLEAR_CONFIRM_SAMPLES) {
        state.active = false;
        state.clearCount = 0;
      }
    } else {
      state.clearCount = 0;
    }
  }
}

static bool startSensor(VL53L1X &sensor, uint8_t xshutPin, uint8_t address) {
  // setAddress() performs an I2C write. If the driver remembers the assigned
  // address from a previous run, move it back to the default while the sensor
  // is still powered. XSHUT then resets the physical sensor to 0x29 as well.
  if (sensor.getAddress() != I2C_ADDRESS_DEFAULT) {
    sensor.setAddress(I2C_ADDRESS_DEFAULT);
  }

  digitalWrite(xshutPin, LOW);
  delay(15);

  digitalWrite(xshutPin, HIGH);
  delay(15);

  sensor.setTimeout(SENSOR_TIMEOUT_MS);
  if (!sensor.init()) {
    digitalWrite(xshutPin, LOW);
    return false;
  }

  // Mode pendek mengurangi pengaruh cahaya sekitar pada jarak lintasan pintu.
  if (!sensor.setDistanceMode(VL53L1X::Short) || sensor.last_status != 0 ||
      !sensor.setMeasurementTimingBudget(MEASUREMENT_BUDGET_US) ||
      sensor.last_status != 0) {
    sensor.setAddress(I2C_ADDRESS_DEFAULT);
    digitalWrite(xshutPin, LOW);
    return false;
  }

  sensor.setAddress(address);
  if (sensor.last_status != 0) {
    // Reset the driver's cached address before putting the sensor back into
    // reset. setAddress() updates that cache even if the write did not ACK.
    sensor.setAddress(I2C_ADDRESS_DEFAULT);
    digitalWrite(xshutPin, LOW);
    return false;
  }

  return true;
}

static void recoverSensor(VL53L1X &sensor, SensorState &state, uint8_t xshutPin,
                          uint8_t address, const char *label, uint32_t now) {
  if (state.online || !timeReached(now, state.retryAt)) {
    return;
  }

  if (!i2cBusReady) {
    state.retryAt = now + SENSOR_RETRY_MS;
    logLine("[ToF %s] dilewati: Wire.begin gagal", label);
    return;
  }

  logLine("[ToF %s] mencoba inisialisasi...", label);
  if (startSensor(sensor, xshutPin, address)) {
    state.online = true;
    state.timeoutCount = 0;
    state.lastRangeMm = 0;
    state.lastRangeWasTimeout = false;
    resetFilter(state);
    logLine("[ToF %s] siap (VL53L1X), alamat I2C 0x%02X", label,
            static_cast<unsigned int>(address));
  } else {
    state.online = false;
    state.retryAt = millis() + SENSOR_RETRY_MS;
    logLine("[ToF %s] belum terbaca; periksa jalur kabel dan pin XSHUT", label);
  }
}

static void readOneSensor(VL53L1X &sensor, SensorState &state,
                          uint16_t triggerMm, uint16_t releaseMm) {
  if (!state.online) {
    state.lastRangeWasTimeout = true;
    return;
  }

  const uint16_t rangeMm = sensor.readRangeSingleMillimeters();
  const VL53L1X::RangeStatus rangeStatus = sensor.ranging_data.range_status;
  if (sensor.timeoutOccurred() || sensor.last_status != 0 ||
      rangeMm == UINT16_MAX || rangeStatus == VL53L1X::HardwareFail) {
    addMeasurement(state, rangeMm, true, triggerMm, releaseMm);
    return;
  }

  if (rangeStatus == VL53L1X::OutOfBoundsFail ||
      rangeStatus == VL53L1X::SignalFail) {
    addMeasurement(state, UINT16_MAX, false, triggerMm, releaseMm);
    return;
  }

  if (rangeStatus != VL53L1X::RangeValid &&
      rangeStatus != VL53L1X::RangeValidMinRangeClipped &&
      rangeStatus != VL53L1X::RangeValidNoWrapCheckFail) {
    // Sampel optik yang tidak pasti tidak mengubah status okupansi.
    state.lastRangeMm = rangeMm;
    state.lastRangeWasTimeout = false;
    state.timeoutCount = 0;
    return;
  }

  addMeasurement(state, rangeMm, false, triggerMm, releaseMm);
}

void initToFSensors() {
  pinMode(PIN_XSHUT_A, OUTPUT);
  pinMode(PIN_XSHUT_B, OUTPUT);
  digitalWrite(PIN_XSHUT_A, LOW);
  digitalWrite(PIN_XSHUT_B, LOW);
  i2cBusReady = Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  Wire.setTimeOut(50); // Timeout hardware I2C 50ms untuk mencegah bus hang 24/7
  logLine("I2C: Wire.begin=%s | SDA GPIO%d, SCL GPIO%d | XSHUT A GPIO%d, B GPIO%d",
          i2cBusReady ? "OK" : "GAGAL", PIN_I2C_SDA, PIN_I2C_SCL,
          PIN_XSHUT_A, PIN_XSHUT_B);
  loadToFCalibration();
}

void tofReadTask(void *parameter) {
  (void)parameter;
  wdtRegisterCurrentTask("ToFReadTask");

  stateA.retryAt = millis();
  stateB.retryAt = millis();

  for (;;) {
    wdtFeed();

    bool doResetFilter = false;
    ToFThresholdConfig cfg;
    portENTER_CRITICAL(&thresholdMux);
    cfg = thresholdConfig;
    if (pendingFilterReset) {
      doResetFilter = true;
      pendingFilterReset = false;
    }
    portEXIT_CRITICAL(&thresholdMux);

    if (doResetFilter) {
      resetFilter(stateA);
      resetFilter(stateB);
    }

    uint32_t now = millis();
    recoverSensor(sensorA, stateA, PIN_XSHUT_A, I2C_ADDRESS_A, "A", now);
    recoverSensor(sensorB, stateB, PIN_XSHUT_B, I2C_ADDRESS_B, "B", now);

    wdtFeed();

    readOneSensor(sensorA, stateA, cfg.triggerA, cfg.releaseA);
    readOneSensor(sensorB, stateB, cfg.triggerB, cfg.releaseB);

    wdtFeed();

    const SensorSnapshot snapshot = {
        filteredRange(stateA),
        filteredRange(stateB),
        stateA.online,
        stateB.online,
        stateA.lastRangeWasTimeout,
        stateB.lastRangeWasTimeout,
        stateA.active,
        stateB.active,
    };

    // Non-blocking timeout 10ms: jika antrean penuh (misal occupancy task lambat), lewati frame agar tidak deadlock/WDT reboot
    if (xQueueSend(sensorQueue, &snapshot, pdMS_TO_TICKS(10)) != pdTRUE) {
      // Frame dilewati demi kestabilan task sensor 24/7
    }

    wdtFeed();

    if (!stateA.online && !stateB.online) {
      vTaskDelay(pdMS_TO_TICKS(100));
    } else {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
}

bool startToFTask() {
  return xTaskCreatePinnedToCore(tofReadTask, "ToFReadTask", 6144,
                                 nullptr, 3, nullptr, 1) == pdPASS;
}
