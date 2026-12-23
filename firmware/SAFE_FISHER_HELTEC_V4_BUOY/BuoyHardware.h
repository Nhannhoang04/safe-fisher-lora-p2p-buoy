#ifndef SAFE_FISHER_V4_BUOY_HARDWARE_H
#define SAFE_FISHER_V4_BUOY_HARDWARE_H
#ifndef SAFE_FISHER_HOST_TEST
#include <esp_task_wdt.h>
#endif
// Standard V4 connector: ESP RX GPIO39, ESP TX GPIO38.
// Verified against Heltec WiFi_LoRa_32_V4_FactoryTest gps_test().
// Change these only to match the actual GNSS wiring/module baud rate.
#define BUOY_GNSS_RX_PIN 39
#define BUOY_GNSS_TX_PIN 38
#define BUOY_GNSS_BAUD 9600UL
#define BUOY_GNSS_POWER_PIN 34
#define BUOY_GNSS_POWER_ON LOW
#define BUOY_GNSS_WAKE_PIN 40
#define BUOY_GNSS_RESET_PIN 42
inline void buoyGnssBegin() {
  // L76K on the standard V4 8-pin connector: reset is active LOW,
  // standby HIGH forces wake. Configure before starting the UART.
  pinMode(BUOY_GNSS_RESET_PIN, OUTPUT);
  digitalWrite(BUOY_GNSS_RESET_PIN, HIGH);
  pinMode(BUOY_GNSS_WAKE_PIN, OUTPUT);
  digitalWrite(BUOY_GNSS_WAKE_PIN, HIGH);
  pinMode(BUOY_GNSS_POWER_PIN, OUTPUT);
  digitalWrite(BUOY_GNSS_POWER_PIN, BUOY_GNSS_POWER_ON);
  delay(1000); // Startup only, before radio RX/TX begins.
  digitalWrite(BUOY_GNSS_RESET_PIN, LOW);
  delay(150); // L76K reset pulse must exceed 100 ms.
  digitalWrite(BUOY_GNSS_RESET_PIN, HIGH);
  Serial1.begin(BUOY_GNSS_BAUD, SERIAL_8N1, BUOY_GNSS_RX_PIN, BUOY_GNSS_TX_PIN);
  // Startup only, before radio initialization. Enable GGA/RMC and query
  // firmware version; sending commands alone does not prove GPS responded.
  delay(500);
  Serial1.print("$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\r\n");
  Serial1.flush(true); // TX only: preserve any received response in the buffer.
  delay(250);
  Serial1.print("$PCAS06,0*1B\r\n");
  Serial1.flush(true);
}
#ifndef SAFE_FISHER_HOST_TEST
inline void buoyWatchdogBegin() {
  const esp_task_wdt_config_t config = {20000, 0, true};
  esp_err_t result = esp_task_wdt_init(&config);
  if (result == ESP_ERR_INVALID_STATE)
    result = esp_task_wdt_reconfigure(&config);
  if (result == ESP_OK && esp_task_wdt_status(NULL) != ESP_OK)
    esp_task_wdt_add(NULL);
}
inline void buoyWatchdogFeed() { esp_task_wdt_reset(); }
#else
inline void buoyWatchdogBegin() {}
inline void buoyWatchdogFeed() {}
#endif
#endif
