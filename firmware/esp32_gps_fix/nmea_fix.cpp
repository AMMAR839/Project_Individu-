#include "nmea_fix.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
bool digit(char c) {
    return c >= '0' && c <= '9';
}

int hexDigit(char c) {
    if (digit(c)) return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool checkNmea(char *sentence) {
    char *star = std::strchr(sentence, '*');
    if (!star || std::strlen(star) != 3) return false;
    const int high = hexDigit(star[1]);
    const int low = hexDigit(star[2]);
    if (high < 0 || low < 0) return false;
    uint8_t actual = 0;
    for (const char *c = sentence + 1; c < star; ++c) actual ^= static_cast<uint8_t>(*c);
    if (actual != (high * 16 + low)) return false;
    *star = '\0';
    return true;
}

double number(const char *field) {
    char *end = nullptr;
    const double value = std::strtod(field, &end);
    return end != field && *end == '\0' && std::isfinite(value) ? value : NAN;
}

unsigned int satelliteCount(const char *field) {
    const double value = number(field);
    if (value < 0 || value > 99 || !std::isfinite(value) || std::floor(value) != value) return 0;
    return static_cast<unsigned int>(value);
}

bool utcTime(const char *field, uint32_t &outMs) {
    const size_t length = std::strlen(field);
    if (length < 6) return false;
    for (size_t i = 0; i < 6; ++i) {
        if (!digit(field[i])) return false;
    }
    const unsigned int h = 10 * (field[0] - '0') + (field[1] - '0');
    const unsigned int m = 10 * (field[2] - '0') + (field[3] - '0');
    const unsigned int s = 10 * (field[4] - '0') + (field[5] - '0');
    if (h > 23 || m > 59 || s > 60 || (s == 60 && (h != 23 || m != 59))) return false;
    outMs = ((h * 60 + m) * 60 + s) * 1000;
    if (length == 6) return true;
    if (field[6] != '.' || length < 8) return false;
    unsigned int place = 100;
    for (size_t i = 7; i < length; ++i) {
        if (!digit(field[i])) return false;
        outMs += (field[i] - '0') * place;
        place /= 10;
    }
    return true;
}

bool utcDate(const char *field, uint32_t &outDate) {
    if (std::strlen(field) != 6) return false;
    for (size_t i = 0; i < 6; ++i) {
        if (!digit(field[i])) return false;
    }
    const unsigned int day = 10 * (field[0] - '0') + (field[1] - '0');
    const unsigned int month = 10 * (field[2] - '0') + (field[3] - '0');
    const unsigned int year = 2000 + 10 * (field[4] - '0') + (field[5] - '0');
    const unsigned int daysPerMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12 || day < 1) return false;
    const unsigned int maxDay = daysPerMonth[month - 1] + (month == 2 && year % 4 == 0);
    if (day > maxDay) return false;
    outDate = year * 10000 + month * 100 + day;
    return true;
}

double coordinate(const char *field, const char *direction, char positive, char negative, double limit) {
    if (direction[0] != positive && direction[0] != negative) return NAN;
    if (direction[1] != '\0') return NAN;
    const double raw = number(field);
    if (!std::isfinite(raw) || raw < 0) return NAN;
    const double degrees = std::floor(raw / 100);
    const double minutes = raw - degrees * 100;
    const double value = degrees + minutes / 60;
    if (minutes >= 60 || value > limit) return NAN;
    return direction[0] == negative ? -value : value;
}

bool gnssQuality(const char *field) {
    // u-blox GGA quality 1/2/4/5 denotes a GNSS solution; 6 is estimated only.
    return std::strlen(field) == 1 && std::strchr("1245", field[0]);
}

bool validRmcMode(const char *field) {
    // The mode field is optional on older NMEA output. Reject estimated,
    // simulated, manual and no-fix modes when a mode is given.
    return !field[0] || (field[1] == '\0' && std::strchr("ADFRP", field[0]));
}

void displayNumber(char *buffer, size_t size, double value, int decimals) {
    if (std::isfinite(value)) {
        std::snprintf(buffer, size, "%.*f", decimals, value);
    } else {
        std::snprintf(buffer, size, "N/A");
    }
}
}

void NmeaFix::feed(char byte, uint32_t receivedMs) {
    if (byte == '$') {
        sentence_[0] = byte;
        length_ = 1;
        return;
    }
    if (!length_ || byte == '\r') return;
    if (byte == '\n') {
        sentence_[length_] = '\0';
        parse(receivedMs);
        length_ = 0;
    } else if (length_ + 1 < sizeof(sentence_) && byte >= ' ' && byte <= '~') {
        sentence_[length_++] = byte;
    } else {
        length_ = 0;
    }
}

void NmeaFix::parse(uint32_t receivedMs) {
    if (!checkNmea(sentence_)) return;
    char *fields[20] = {sentence_ + 1};
    size_t fieldCount = 1;
    for (char *current = fields[0]; *current; ++current) {
        if (*current != ',') continue;
        if (fieldCount == sizeof(fields) / sizeof(fields[0])) return;
        *current = '\0';
        fields[fieldCount++] = current + 1;
    }
    if (std::strlen(fields[0]) != 5) return;
    const char *kind = fields[0] + 2;
    if (std::strcmp(kind, "GGA") == 0 && fieldCount >= 8) {
        Gga next{};
        next.receivedMs = receivedMs;
        next.satellites = satelliteCount(fields[7]);
        next.latitude = coordinate(fields[2], fields[3], 'N', 'S', 90);
        next.longitude = coordinate(fields[4], fields[5], 'E', 'W', 180);
        next.altitudeMsl = fieldCount > 10 && std::strcmp(fields[10], "M") == 0 ? number(fields[9]) : NAN;
        next.positionValid = gnssQuality(fields[6]) && utcTime(fields[1], next.utcMs) &&
            std::isfinite(next.latitude) && std::isfinite(next.longitude);
        gga_ = next;
        satellitesCurrent_ = true;
        if (!gga_.positionValid) fixCurrent_ = false;
    } else if (std::strcmp(kind, "RMC") == 0 && fieldCount >= 10) {
        Rmc next{};
        next.receivedMs = receivedMs;
        const double knots = number(fields[7]);
        next.speedKmh = knots >= 0 ? knots * 1.852 : NAN;
        next.positionValid = std::strcmp(fields[2], "A") == 0 &&
            (fieldCount <= 12 || validRmcMode(fields[12])) &&
            utcTime(fields[1], next.utcMs) && utcDate(fields[9], next.utcDate) &&
            std::isfinite(coordinate(fields[3], fields[4], 'N', 'S', 90)) &&
            std::isfinite(coordinate(fields[5], fields[6], 'E', 'W', 180));
        rmc_ = next;
        if (!rmc_.positionValid) fixCurrent_ = false;
    } else {
        return;
    }
    acceptPair(receivedMs);
}

void NmeaFix::acceptPair(uint32_t nowMs) {
    if (!gga_.positionValid || !rmc_.positionValid || gga_.utcMs != rmc_.utcMs) return;
    // A repeated or older GPS epoch cannot refresh the age or re-arm a lost fix.
    if (haveFixEpoch_ && (rmc_.utcDate < lastUtcDate_ ||
        (rmc_.utcDate == lastUtcDate_ && rmc_.utcMs <= lastUtcMs_))) return;
    const uint32_t ggaAge = nowMs - gga_.receivedMs;
    const uint32_t rmcAge = nowMs - rmc_.receivedMs;
    const uint32_t age = ggaAge > rmcAge ? ggaAge : rmcAge;
    if (age > maxAgeMs) return;
    lastReading_ = {gga_.latitude, gga_.longitude, gga_.altitudeMsl, rmc_.speedKmh, age,
        gga_.satellites, true};
    lastUtcDate_ = rmc_.utcDate;
    lastUtcMs_ = rmc_.utcMs;
    fixReceivedMs_ = nowMs - age;
    haveFixEpoch_ = fixCurrent_ = true;
}

GpsReading NmeaFix::reading(uint32_t nowMs) {
    const uint32_t age = haveFixEpoch_ ? nowMs - fixReceivedMs_ : UINT32_MAX;
    if (age > maxAgeMs) fixCurrent_ = false;
    if (nowMs - gga_.receivedMs > maxAgeMs) satellitesCurrent_ = false;
    if (fixCurrent_) {
        GpsReading latest = lastReading_;
        latest.ageMs = age;
        return latest;
    }
    const unsigned int satellites = satellitesCurrent_ ? gga_.satellites : 0;
    return {NAN, NAN, NAN, NAN, age, satellites, false};
}

int formatGpsReading(char *buffer, size_t size, const GpsReading &reading, double compassHeading) {
    char lat[24], lon[24], altitude[24], speed[24], heading[24];
    displayNumber(lat, sizeof(lat), reading.latitude, 7);
    displayNumber(lon, sizeof(lon), reading.longitude, 7);
    displayNumber(altitude, sizeof(altitude), reading.altitudeMsl, 2);
    displayNumber(speed, sizeof(speed), reading.speedKmh, 2);
    displayNumber(heading, sizeof(heading), compassHeading, 1);
    return std::snprintf(buffer, size, "Lat: %s Lon: %s Alt: %s%s Spd: %s%s Head: %s Sats: %u Fix: %u Age_ms: %lu",
        lat, lon, altitude, std::isfinite(reading.altitudeMsl) ? "m" : "",
        speed, std::isfinite(reading.speedKmh) ? "km/h" : "", heading, reading.satellites, reading.fix ? 1u : 0u,
        static_cast<unsigned long>(reading.ageMs));
}
