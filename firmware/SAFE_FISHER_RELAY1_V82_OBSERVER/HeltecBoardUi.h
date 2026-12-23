#ifndef SAFE_FISHER_HELTEC_BOARD_UI_H
#define SAFE_FISHER_HELTEC_BOARD_UI_H

// Heltec WiFi LoRa 32 V3/V3.2 UI power and liveness service.
// Vext powers both the onboard OLED and the RF switch and is active LOW.
namespace sfheltec {

class BoardUi {
public:
  BoardUi() : heartbeatAt_(0), ledOn_(false), oledDetected_(false), oledReady_(false) {}

  void begin(SSD1306Wire &display, uint8_t role) {
    pinMode(Vext, OUTPUT);
    pinMode(LED, OUTPUT);
    setLed(true);
    pinMode(RST_OLED, OUTPUT);

    // V3/V3.2 uses active-LOW Vext. A real OFF->ON sequence also recovers an
    // SSD1306 left in an undefined state by a reset or interrupted upload.
    for (uint8_t attempt = 1; attempt <= 3 && !oledDetected_; ++attempt) {
      digitalWrite(Vext, HIGH);
      delay(100);
      digitalWrite(Vext, LOW);
      delay(250);

      digitalWrite(RST_OLED, LOW);
      delay(30);
      digitalWrite(RST_OLED, HIGH);
      delay(150);

      Wire.begin(SDA_OLED, SCL_OLED, 100000);
      Wire.beginTransmission(0x3c);
      const uint8_t i2cError = Wire.endTransmission();
      oledDetected_ = i2cError == 0;
      Serial.printf("[OLED PROBE] attempt=%u addr=0x3C result=%u (%s)\n",
                    unsigned(attempt), unsigned(i2cError),
                    oledDetected_ ? "ACK" : "NO_ACK");
    }

    // I2C ACK does not prove that OLED buffers were allocated.
    oledReady_ = display.init();
    if (oledReady_) {
      display.setContrast(255);
      display.setFont(ArialMT_Plain_10);
      display.clear();
      display.drawString(0, 0, "SAFE FISHER");
      display.drawString(0, 16, "HELTEC V3.2 UI OK");
      display.drawString(0, 32, role == 33 ? "RELAY 1 / NODE 21"
                                          : role == 34 ? "RELAY 2 / NODE 22"
                                                       : "MOTHER / NODE F0");
      display.display();
    } else {
      Serial.printf("[OLED INIT] failed; continuing GNSS/radio/SOS without display\n");
    }

    Serial.printf("[HELTEC UI] role=%02X Vext=%u LED=%u OLED SDA=%u SCL=%u "
                  "RST=%u addr=0x3C OLED_ACK=%s\n",
                  role, unsigned(Vext), unsigned(LED), unsigned(SDA_OLED),
                  unsigned(SCL_OLED), unsigned(RST_OLED),
                  oledDetected_ ? "YES" : "NO");
    delay(800);
    setLed(false);
    heartbeatAt_ = millis();
  }

  bool oledReady() const { return oledReady_; }

  void keepPowerOn() { digitalWrite(Vext, LOW); }

  // Short, nonblocking pulse once per second. This proves loop() is alive
  // without delaying ACK scheduling or RF receive handling.
  void service() {
    const uint32_t elapsed = millis() - heartbeatAt_;
    if (!oledDetected_) {
      if (elapsed >= 250UL) {
        heartbeatAt_ = millis();
        setLed(!ledOn_);
      }
      return;
    }
    if (elapsed >= 1000UL) {
      heartbeatAt_ = millis();
      setLed(true);
    } else if (ledOn_ && elapsed >= 150UL) {
      setLed(false);
    }
  }

private:
  uint32_t heartbeatAt_;
  bool ledOn_;
  bool oledDetected_;
  bool oledReady_;

  void setLed(bool on) {
    ledOn_ = on;
    digitalWrite(LED, on ? HIGH : LOW);
  }
};

} // namespace sfheltec

#endif
