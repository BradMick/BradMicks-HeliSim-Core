#ifndef BMKHS_HELISIM_DLL_ARMA_WRITER_H
#define BMKHS_HELISIM_DLL_ARMA_WRITER_H

#include "functions/engine/engine.h"
#include "functions/input/input.h"
#include "functions/math/math.h"

#include <charconv>
#include <cmath>
#include <string>
#include <string_view>

namespace bmkhs {

//Writes the answer. Fixed decimals: enough for a map's meters and a fuel flow alike
struct Writer {
    std::string text;

    void next() { if (!text.empty() && text.back() != '[') text += ','; }
    void open() { next(); text += '['; }
    void close() { text += ']'; }
    void put(double value) {
        next();
        char digits[400];
        const std::to_chars_result end = std::to_chars(digits, digits + sizeof(digits), std::isfinite(value) ? value : 0.0,
            std::chars_format::fixed, 7);
        text.append(digits, end.ptr);
    }
    void put(bool value) { next(); text += value ? "true" : "false"; }
    void put(const Vec3& v) { open(); put(v.x); put(v.y); put(v.z); close(); }
    void put(const double v[3]) { put(Vec3{v[0], v[1], v[2]}); }
    void put(std::string_view value) {
        next();
        text += '"';
        for (const char c : value) {
            if (c == '"') text += '"';
            text += c;
        }
        text += '"';
    }
    void put(const char* value) { put(std::string_view(value)); }
};

//The SQF's words for these
inline const char* stateName(EngState state) {
    return state == EngState::on ? "ON" : state == EngState::starting ? "STARTING" : "OFF";
}
inline const char* leverName(EngPowerLeverState lever) {
    return lever == EngPowerLeverState::fly ? "FLY" : lever == EngPowerLeverState::idle ? "IDLE" : "OFF";
}
inline const char* regimeName(AutoPedalRegime regime) {
    switch (regime) {
        case AutoPedalRegime::ntt:  return "ntt";
        case AutoPedalRegime::aero: return "aero";
        case AutoPedalRegime::taxi: return "taxi";
        default:                    return "hdg";
    }
}

}

#endif
