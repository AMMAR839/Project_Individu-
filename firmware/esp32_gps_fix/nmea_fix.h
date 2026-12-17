#ifndef ESP32_GPS_NMEA_FIX_H
#define ESP32_GPS_NMEA_FIX_H

#include <cstddef>
#include <cstdint>

struct GpsReading {
    double latitude;
    double longitude;
    double altitudeMsl;
    double speedKmh;
    uint32_t ageMs;
    unsigned int satellites;
    bool fix;
};

class NmeaFix {
public:
    static constexpr uint32_t maxAgeMs = 2000;

    void feed(char byte, uint32_t receivedMs);
    GpsReading reading(uint32_t nowMs);

private:
    struct Gga {
        uint32_t utcMs;
        uint32_t receivedMs;
        double latitude;
        double longitude;
        double altitudeMsl;
        unsigned int satellites;
        bool positionValid;
    };

    struct Rmc {
        uint32_t utcMs;
        uint32_t utcDate;
        uint32_t receivedMs;
        double speedKmh;
        bool positionValid;
    };

    void parse(uint32_t receivedMs);
    void acceptPair(uint32_t nowMs);

    char sentence_[128]{};
    size_t length_ = 0;
    Gga gga_{};
    Rmc rmc_{};
    GpsReading lastReading_{};
    uint32_t lastUtcMs_ = 0;
    uint32_t lastUtcDate_ = 0;
    uint32_t fixReceivedMs_ = 0;
    bool haveFixEpoch_ = false;
    bool fixCurrent_ = false;
    bool satellitesCurrent_ = false;
};

// Prints the existing Jetson protocol with the receiver-derived validity fields.
int formatGpsReading(char *buffer, size_t size, const GpsReading &reading, double compassHeading);

#endif
