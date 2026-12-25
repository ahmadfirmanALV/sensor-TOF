#pragma once

#include <Arduino.h>

struct ToFThresholdConfig {
  uint16_t baselineA;
  uint16_t triggerA;
  uint16_t releaseA;
  uint16_t baselineB;
  uint16_t triggerB;
  uint16_t releaseB;
  bool calibrated;
};

// Inisialisasi pin hardware XSHUT, I2C, dan muat kalibrasi NVS untuk dua sensor VL53L1X
void initToFSensors();

// Jalankan FreeRTOS Task pembacaan sensor pada Core 1
bool startToFTask();

// Fungsi implementasi task FreeRTOS
void tofReadTask(void *parameter);

// Kalibrasi jarak awal (baseline) agar ambang deteksi fleksibel mengikuti lokasi pemasangan
bool setToFInitialLength(uint16_t baselineAMm, uint16_t baselineBMm);
void resetToFCalibrationFilter();
ToFThresholdConfig getToFThresholdConfig();
