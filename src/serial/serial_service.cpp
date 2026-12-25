#include "serial/serial_service.h"
#include "config.h"
#include "wdt/wdt_service.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool enqueueCommand(CommandType type, uint16_t paramA = 0, uint16_t paramB = 0) {
  const Command command = {type, paramA, paramB};
  return commandQueue != nullptr && xQueueSend(commandQueue, &command, 0) == pdTRUE;
}

static void trimSpaces(char *str) {
  char *start = str;
  while (*start == ' ' || *start == '\t') {
    ++start;
  }
  if (start != str) {
    memmove(str, start, strlen(start) + 1);
  }
  size_t len = strlen(str);
  while (len > 0 && (str[len - 1] == ' ' || str[len - 1] == '\t')) {
    str[--len] = '\0';
  }
}

static void processSerialInput() {
  static char input[32];
  static uint8_t length = 0;

  while (Serial.available() > 0) {
    const char received = static_cast<char>(Serial.read());
    if (received == '\r') {
      continue;
    }
    if (received != '\n') {
      if (length < sizeof(input) - 1) {
        input[length++] = static_cast<char>(tolower(static_cast<unsigned char>(received)));
      }
      continue;
    }

    input[length] = '\0';
    trimSpaces(input);

    if (strcmp(input, "r") == 0 || strcmp(input, "reset") == 0) {
      if (!enqueueCommand(CommandType::ResetCount)) {
        logLine("[SERIAL] Antrean perintah penuh; coba lagi");
      }
    } else if (strcmp(input, "s") == 0 || strcmp(input, "set") == 0) {
      if (!enqueueCommand(CommandType::SetInitialLengthAuto)) {
        logLine("[SERIAL] Antrean perintah penuh; coba lagi");
      }
    } else if (strncmp(input, "s ", 2) == 0 || strncmp(input, "set ", 4) == 0) {
      const char *args = (input[1] == ' ') ? (input + 2) : (input + 4);
      unsigned int valA = 0;
      unsigned int valB = 0;
      const int parsed = sscanf(args, "%u %u", &valA, &valB);
      if (parsed == 1 && valA <= UINT16_MAX) {
        if (!enqueueCommand(CommandType::SetInitialLengthManual,
                            static_cast<uint16_t>(valA),
                            static_cast<uint16_t>(valA))) {
          logLine("[SERIAL] Antrean perintah penuh; coba lagi");
        }
      } else if (parsed == 2 && valA <= UINT16_MAX && valB <= UINT16_MAX) {
        if (!enqueueCommand(CommandType::SetInitialLengthManual,
                            static_cast<uint16_t>(valA),
                            static_cast<uint16_t>(valB))) {
          logLine("[SERIAL] Antrean perintah penuh; coba lagi");
        }
      } else {
        logLine("[SERIAL] Format salah. Gunakan: S | S <mm> | S <mmA> <mmB>");
      }
    } else if (strcmp(input, "st") == 0 || strcmp(input, "status") == 0) {
      if (!enqueueCommand(CommandType::ShowStatus)) {
        logLine("[SERIAL] Antrean perintah penuh; coba lagi");
      }
    } else if (strcmp(input, "w") == 0 || strcmp(input, "wifi") == 0) {
      if (!enqueueCommand(CommandType::StartWifiPortal)) {
        logLine("[SERIAL] Antrean perintah penuh; coba lagi");
      }
    } else if (strcmp(input, "c") == 0 || strcmp(input, "cloud") == 0) {
      if (!enqueueCommand(CommandType::SyncThingSpeak)) {
        logLine("[SERIAL] Antrean perintah penuh; coba lagi");
      }
    } else if (strcmp(input, "h") == 0 || strcmp(input, "help") == 0) {
      logLine("--- Daftar Perintah Serial ---");
      logLine("  R / RESET          : Reset hitungan okupansi menjadi 0");
      logLine("  S / SET            : Set jarak awal (baseline) otomatis dari bacaan sensor saat ini");
      logLine("  S <mm>             : Set jarak awal manual untuk sensor A & B (200-4000 mm)");
      logLine("  S <mmA> <mmB>      : Set jarak awal manual terpisah untuk sensor A & B");
      logLine("  ST / STATUS        : Tampilkan status sensor, kalibrasi, Wi-Fi, ThingSpeak, & WDT");
      logLine("  W / WIFI           : Buka Web Captive Portal WiFiManager (AP mode)");
      logLine("  C / CLOUD          : Sinkronisasi manual data ke ThingSpeak");
      logLine("  H / HELP           : Tampilkan panduan perintah serial ini");
    } else if (strlen(input) > 0) {
      logLine("Perintah tidak dikenal. Ketik H untuk bantuan.");
    }
    length = 0;
  }
}

void initSerialService() {
  // Serial.begin sudah dipanggil di awal setup
}

void serialTask(void *parameter) {
  (void)parameter;
  wdtRegisterCurrentTask("SerialTask");

  for (;;) {
    wdtFeed();
    processSerialInput();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

bool startSerialTask() {
  return xTaskCreatePinnedToCore(serialTask, "SerialTask", 4096,
                                 nullptr, 1, nullptr, 1) == pdPASS;
}
