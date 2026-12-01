#include "sensor/tof_sensor.h"
#include "config.h"
#include "wdt/wdt_service.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <VL53L1X.h>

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

enum class ToFModel : uint8_t { Unknown, VL53L0, VL53L1 };
enum class ReadResult : uint8_t { Valid, NoTarget, Invalid, Failure };

class ToFSensor {
public:
  void setTimeout(uint16_t timeoutMs) {
    sensorL0.setTimeout(timeoutMs);
    sensorL1.setTimeout(timeoutMs);
  }

  uint8_t getAddress() {
    return model == ToFModel::VL53L1 ? sensorL1.getAddress()
                                     : sensorL0.getAddress();
  }

  void setAddress(uint8_t address) {
    if (model == ToFModel::VL53L1) {
      sensorL1.setAddress(address);
    } else {
      sensorL0.setAddress(address);
    }
  }

  bool init(const char *label) {
    if (model == ToFModel::VL53L0) {
      return sensorL0.init();
    }
    if (model == ToFModel::VL53L1) {
      return sensorL1.init();
    }

    // Coba identifikasi lewat driver: keduanya memeriksa ID chip sebelum
    // menginisialisasi konfigurasi pengukurannya.
    logLine("[ToF %s] mencoba driver VL53L0X...", label);
    if (sensorL0.init()) {
      model = ToFModel::VL53L0;
      return true;
    }
    logLine("[ToF %s] driver VL53L0X gagal (I2C status=%u); lanjut VL53L1X",
            label, static_cast<unsigned int>(sensorL0.last_status));

    logLine("[ToF %s] mencoba driver VL53L1X...", label);
    if (sensorL1.init()) {
      model = ToFModel::VL53L1;
      return true;
    }
    logLine("[ToF %s] driver VL53L1X gagal (I2C status=%u)", label,
            static_cast<unsigned int>(sensorL1.last_status));
    return false;
  }

  bool configure(uint32_t budgetUs) {
    if (model == ToFModel::VL53L0) {
      return sensorL0.setMeasurementTimingBudget(budgetUs) &&
             sensorL0.last_status == 0;
    }
    if (model == ToFModel::VL53L1) {
      return sensorL1.setDistanceMode(VL53L1X::Short) &&
             sensorL1.setMeasurementTimingBudget(budgetUs) &&
             sensorL1.last_status == 0;
    }
    return false;
  }

  uint8_t lastStatus() const {
    return model == ToFModel::VL53L1 ? sensorL1.last_status
                                     : sensorL0.last_status;
  }

  const char *modelName() const {
    if (model == ToFModel::VL53L0) {
      return "VL53L0X";
    }
    if (model == ToFModel::VL53L1) {
      return "VL53L1X";
    }
    return "VL53L0/1X?";
  }

  ReadResult readSingle(uint16_t &rangeMm) {
    if (model == ToFModel::VL53L0) {
      rangeMm = sensorL0.readRangeSingleMillimeters();
      return (sensorL0.timeoutOccurred() || sensorL0.last_status != 0 ||
              rangeMm == UINT16_MAX)
                 ? ReadResult::Failure
                 : ReadResult::Valid;
    }

    if (model == ToFModel::VL53L1) {
      rangeMm = sensorL1.readRangeSingleMillimeters();
      if (sensorL1.timeoutOccurred() || sensorL1.last_status != 0 ||
          rangeMm == UINT16_MAX) {
        return ReadResult::Failure;
      }

      switch (sensorL1.ranging_data.range_status) {
      case VL53L1X::RangeValid:
      case VL53L1X::RangeValidMinRangeClipped:
      case VL53L1X::RangeValidNoWrapCheckFail:
        return ReadResult::Valid;
      case VL53L1X::OutOfBoundsFail:
      case VL53L1X::SignalFail:
        return ReadResult::NoTarget;
      case VL53L1X::HardwareFail:
        return ReadResult::Failure;
      default:
        return ReadResult::Invalid;
      }
    }

    rangeMm = UINT16_MAX;
    return ReadResult::Failure;
  }

private:
  VL53L0X sensorL0;
  VL53L1X sensorL1;
  ToFModel model = ToFModel::Unknown;
};

static ToFSensor sensorA;
static ToFSensor sensorB;
static SensorState stateA;
static SensorState stateB;
static bool i2cBusReady = false;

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

static bool startSensor(ToFSensor &sensor, uint8_t xshutPin, uint8_t address,
                        const char *label) {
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

  Wire.beginTransmission(I2C_ADDRESS_DEFAULT);
  const uint8_t pingStatus = Wire.endTransmission();
  if (pingStatus != 0) {
    logLine("[I2C %s] tidak ada ACK di 0x%02X (Wire status=%u)", label,
            static_cast<unsigned int>(I2C_ADDRESS_DEFAULT),
            static_cast<unsigned int>(pingStatus));
    digitalWrite(xshutPin, LOW);
    return false;
  }
  logLine("[I2C %s] perangkat menjawab di 0x%02X", label,
          static_cast<unsigned int>(I2C_ADDRESS_DEFAULT));

  sensor.setTimeout(SENSOR_TIMEOUT_MS);
  if (!sensor.init(label)) {
    digitalWrite(xshutPin, LOW);
    return false;
  }

  if (!sensor.configure(MEASUREMENT_BUDGET_US)) {
    sensor.setAddress(I2C_ADDRESS_DEFAULT);
    digitalWrite(xshutPin, LOW);
    return false;
  }

  sensor.setAddress(address);
  if (sensor.lastStatus() != 0) {
    // Reset the driver's cached address before putting the sensor back into
    // reset. setAddress() updates that cache even if the write did not ACK.
    sensor.setAddress(I2C_ADDRESS_DEFAULT);
    digitalWrite(xshutPin, LOW);
    return false;
  }

  return true;
}

static void recoverSensor(ToFSensor &sensor, SensorState &state, uint8_t xshutPin,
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
  if (startSensor(sensor, xshutPin, address, label)) {
    state.online = true;
    state.timeoutCount = 0;
    state.lastRangeMm = 0;
    state.lastRangeWasTimeout = false;
    resetFilter(state);
    logLine("[ToF %s] siap (%s), alamat I2C 0x%02X", label, sensor.modelName(),
            static_cast<unsigned int>(address));
  } else {
    state.online = false;
    state.retryAt = millis() + SENSOR_RETRY_MS;
    logLine("[ToF %s] belum terbaca; periksa jalur kabel dan pin XSHUT", label);
  }
}

static void readOneSensor(ToFSensor &sensor, SensorState &state,
                          uint16_t triggerMm, uint16_t releaseMm) {
  if (!state.online) {
    state.lastRangeWasTimeout = true;
    return;
  }

  uint16_t rangeMm = UINT16_MAX;
  const ReadResult result = sensor.readSingle(rangeMm);
  if (result == ReadResult::Failure) {
    addMeasurement(state, rangeMm, true, triggerMm, releaseMm);
    return;
  }

  if (result == ReadResult::NoTarget) {
    addMeasurement(state, UINT16_MAX, false, triggerMm, releaseMm);
    return;
  }

  if (result == ReadResult::Invalid) {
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
}

void tofReadTask(void *parameter) {
  (void)parameter;
  wdtRegisterCurrentTask("ToFReadTask");

  stateA.retryAt = millis();
  stateB.retryAt = millis();

  for (;;) {
    wdtFeed();

    uint32_t now = millis();
    recoverSensor(sensorA, stateA, PIN_XSHUT_A, I2C_ADDRESS_A, "A", now);
    recoverSensor(sensorB, stateB, PIN_XSHUT_B, I2C_ADDRESS_B, "B", now);

    wdtFeed();

    readOneSensor(sensorA, stateA, SENSOR_A_TRIGGER_MM, SENSOR_A_RELEASE_MM);
    readOneSensor(sensorB, stateB, SENSOR_B_TRIGGER_MM, SENSOR_B_RELEASE_MM);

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
