/* ----------------------------------------------------------------------------
Function: armaCarryNames, armaCarryOut, armaCarryIn

Description:
    What an aircraft carries from one Core to the other when the player switches
    between the SQF and this DLL in flight, so nothing starts afresh: every group's
    running state (functions/net/carry.h), then every loop's memory. The aircraft's
    variables by name go apart (armaVars).

    Out, a word is the SQF's; in, its place among them (fn_dllSwitch).

Parameters:
    id    - The SQF's number for the aircraft [Number]
    state - In: every variable's numbers in armaCarryNames' order, then every
            loop's [Array]

Returns:
    armaCarryNames - The variables [String]
    armaCarryOut   - [values, loops] for parseSimpleArray [String]
    armaCarryIn    - Empty, or what is wrong [String]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/net/carry.h"

namespace bmkhs {

namespace {

std::array<std::span<const Carried>, 4> groups() {
    return {coreCarried(), fmcCarried(), damageCarried(), suspensionCarried()};
}

void carryAll(Carrier& c, Heli& h) {
    c.open();
    for (const std::span<const Carried> group : groups()) for (const Carried& carried : group) carried.carry(c, h);
    c.close();
    //The loops, in fn_dllSwitch's order
    c.open();
    for (EngineRuntime& runtime : h.engineRuntime) c(runtime.pid_engine);
    c(h.input.rateCommandPitch.pid);
    c(h.input.rateCommandRoll.pid);
    c(h.input.rateCommandYaw.pid);
    c(h.fmc.pid_autoPedalHdg);
    c(h.fmc.pid_autoPedalNtt);
    c(h.fmc.pid_autoPedalAero);
    fmcLoops(c, h);
    c.close();
}

}

std::string armaCarryNames() {
    Writer w;
    w.open();
    for (const std::span<const Carried> group : groups()) for (const Carried& carried : group) w.put(carried.name);
    w.close();
    return w.text;
}
std::string armaCarryOut(int id) {
    Writer w;
    Carrier c{.out = &w};
    w.open();
    carryAll(c, coreHeli(id));
    w.close();
    return w.text;
}

std::string armaCarryIn(int id, const std::vector<double>& state) {
    Heli& heli = coreHeli(id);
    if (!heli.configured) return "The aircraft is not configured here.";
    Carrier c{.in = &state};
    carryAll(c, heli);
    if (c.at != state.size()) return "The SQF hands over " + std::to_string(state.size()) + " numbers, this DLL reads " + std::to_string(c.at) + ".";
    //It has been flying: not its first frame, whatever its engine is doing
    heli.engFirstFrame = false;
    heli.input.autoPedalFeed.reset();
    return "";
}

}
