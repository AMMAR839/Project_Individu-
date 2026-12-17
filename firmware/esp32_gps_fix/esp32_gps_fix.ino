#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include "nmea_fix.h"

namespace {
constexpr unsigned long kBaud = 115200;
constexpr int kGpsRx = 3;
constexpr int kGpsTx = 1;
constexpr int kReportRx = 16;
constexpr int kReportTx = 17;
constexpr int kSda = 21;
constexpr int kScl = 22;
constexpr uint8_t kOledAddress = 0x3c;
constexpr uint8_t kCompassAddress = 0x0d;
constexpr uint32_t kReportIntervalMs = 300;
constexpr uint32_t kDisplayIntervalMs = 600;

NmeaFix gps;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledReady = false;
bool compassReady = false;
uint32_t lastReportMs = 0;
uint32_t lastDisplayMs = 0;

bool responds(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

bool compassWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(kCompassAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

double compassHeading() {
    if (!compassReady) return NAN;
    Wire.beginTransmission(kCompassAddress);
    Wire.write(uint8_t{0});
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kCompassAddress, uint8_t{6}) != 6) {
        compassReady = false;
        return NAN;
    }
    const uint16_t xLow = Wire.read();
    const uint16_t xHigh = Wire.read();
    const uint16_t yLow = Wire.read();
    const uint16_t yHigh = Wire.read();
    Wire.read();
    Wire.read();
    const int16_t x = static_cast<int16_t>(xLow | (xHigh << 8));
    const int16_t y = static_cast<int16_t>(yLow | (yHigh << 8));
    if (x == 0 && y == 0) return NAN;
    const double degrees = atan2(y, x) * (180.0 / PI);
    return degrees < 0.0 ? degrees + 360.0 : degrees;
}

void showNumber(const char *label, double value, int decimals) {
    oled.print(label);
    if (isfinite(value)) oled.println(value, decimals);
    else oled.println("N/A");
}

void showReading(const GpsReading &reading, double heading, uint32_t nowMs) {
    if (!oledReady || nowMs - lastDisplayMs < kDisplayIntervalMs) return;
    lastDisplayMs = nowMs;
    if (!responds(kOledAddress)) {
        oledReady = false;
        return;
    }
    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.print(reading.fix ? "GPS FIX  Sats: " : "NO FIX   Sats: ");
    oled.println(reading.satellites);
    showNumber("Lat: ", reading.latitude, 6);
    showNumber("Lon: ", reading.longitude, 6);
    showNumber("Alt m: ", reading.altitudeMsl, 1);
    showNumber("Spd km/h: ", reading.speedKmh, 1);
    showNumber("Head deg: ", heading, 1);
    oled.display();
}
}

void setup() {
    Serial.setRxBufferSize(1024);
    Serial.begin(kBaud, SERIAL_8N1, kGpsRx, kGpsTx);
    Serial2.begin(kBaud, SERIAL_8N1, kReportRx, kReportTx);

    if (Wire.begin(kSda, kScl)) {
        Wire.setTimeOut(15);
        oledReady = responds(kOledAddress) && oled.begin(SSD1306_SWITCHCAPVCC, kOledAddress, false, false);
        if (oledReady) {
            oled.setTextSize(1);
            oled.setTextColor(SSD1306_WHITE);
        }
        compassReady = responds(kCompassAddress) &&
            compassWrite(0x0b, 1) && compassWrite(0x09, 0x1d);
    }
}

void loop() {
    while (Serial.available() > 0) {
        gps.feed(static_cast<char>(Serial.read()), millis());
    }
    const uint32_t nowMs = millis();
    if (nowMs - lastReportMs >= kReportIntervalMs) {
        lastReportMs = nowMs;
        const GpsReading reading = gps.reading(nowMs);
        const double heading = compassHeading();
        char line[176];
        const int length = formatGpsReading(line, sizeof(line), reading, heading);
        if (length >= 0 && static_cast<size_t>(length) < sizeof(line)) Serial2.println(line);
        showReading(reading, heading, nowMs);
    }
    delay(1);
}
