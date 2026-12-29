#ifndef BMKHS_HELISIM_DLL_CARRY_H
#define BMKHS_HELISIM_DLL_CARRY_H

#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"

#include <array>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace bmkhs {

//The aircraft's running state, everything the next machine to fly it needs to carry on from: one list, read and
//written alike. It goes to the other Core when a player switches in flight, and to every other machine in a
//multiplayer game (coreNetSend, coreNetReceive).
struct Carrier {
    Writer* out = nullptr;
    const std::vector<double>* in = nullptr;
    std::size_t at = 0;

    double read() { return at < in->size() ? (*in)[at++] : (++at, 0.0); }
    void open()  { if (out) out->open(); }
    void close() { if (out) out->close(); }

    void operator()(double& v) { if (out) out->put(v); else v = read(); }
    void operator()(bool& v)   { if (out) out->put(v); else v = read() > 0.5; }
    void operator()(int& v)    { if (out) out->put(static_cast<double>(v)); else v = static_cast<int>(read()); }
    void operator()(Vec3& v) {
        if (out) out->put(v);
        else { v.x = read(); v.y = read(); v.z = read(); }
    }
    //A map position: in, its whole meters and the rest, as armaState has one
    void position(Vec3& v) {
        if (out) { out->put(v); return; }
        Vec3 whole;
        Vec3 rest;
        (*this)(whole);
        (*this)(rest);
        v = whole + rest;
    }
    //Out, the SQF's word for it; in, its place among them
    template <typename Enum, std::size_t N>
    void word(Enum& v, const std::array<const char*, N>& words) {
        if (out) out->put(words[static_cast<std::size_t>(v)]);
        else v = static_cast<Enum>(static_cast<int>(read()));
    }
    void operator()(EngState& v)           { word(v, std::array{"OFF", "STARTING", "ON"}); }
    void operator()(EngPowerLeverState& v) { word(v, std::array{"OFF", "IDLE", "FLY"}); }
    void operator()(AutoPedalRegime& v)    { word(v, std::array{"hdg", "ntt", "aero", "taxi"}); }
    void operator()(std::optional<double>& v) {
        bool known   = v.has_value();
        double value = v.value_or(0.0);
        (*this)(known);
        (*this)(value);
        if (in) v = known ? std::optional<double>(value) : std::nullopt;
    }
    void operator()(Pid& pid) {
        open();
        (*this)(pid.integral);
        (*this)(pid.prevError);
        (*this)(pid.derivFilt);
        close();
    }
    template <typename T>
    void each(std::vector<T>& list) {
        open();
        for (std::size_t i = 0; i < list.size(); ++i) {
            T v = list[i];
            (*this)(v);
            list[i] = v;
        }
        close();
    }
    //A value for each blade of each rotor
    void blades(std::vector<std::vector<double>>& rotors) {
        open();
        for (std::vector<double>& rotor : rotors) each(rotor);
        close();
    }
    template <typename T>
    void engines(Heli& h, T EngineRuntime::*field) {
        open();
        for (EngineRuntime& runtime : h.engineRuntime) (*this)(runtime.*field);
        close();
    }
    template <typename T>
    void rotors(Heli& h, T SimpleRotorRuntime::*field) {
        open();
        for (SimpleRotorRuntime& runtime : h.simpleRotorRuntime) (*this)(runtime.*field);
        close();
    }
};

//One of the SQF's variables, and where it is here
struct Carried {
    const char* name;
    void (*carry)(Carrier& c, Heli& h);
};

//Each group's own. A name in Heli::vars, bound or not, travels without being listed.
std::span<const Carried> coreCarried();
std::span<const Carried> fmcCarried();
std::span<const Carried> damageCarried();
std::span<const Carried> suspensionCarried();
//The FMC's loops, in the order the SQF's fn_dllSwitch hands them over
void fmcLoops(Carrier& c, Heli& h);

}

#endif