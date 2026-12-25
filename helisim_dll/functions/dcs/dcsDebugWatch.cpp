/* ----------------------------------------------------------------------------
Function: dcsDebugWatch

Description:
    Core's lines for the HeliSim debug window, the first its title. The EFM gives
    them to the cockpit, and to DCS's own ed_fm_debug_watch. DCS's weight less the
    fuel Core adds to it is the aircraft, its crew and what is loaded on it.

    The same at every level DCS asks for. Nothing before Core is up.

Parameters:
    level  - DCS's verbosity: 0 brief, 1 normal, 2 full. Not read [Number]
    buffer - Filled: the text [String]
    size   - How much it holds [Number]

Returns:
    Characters written [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"

#include "functions/core/core.hpp"

#include <algorithm>
#include <cstdio>

unsigned long long dcsDebugWatch(int, char* buffer, unsigned long long size) {
    const bmkhs::Heli& heli = bmkhs::coreHeli(bmkhs::DCS_HELI);
    const bmkhs::Dcs& dcs   = bmkhs::dcsEntry();
    if (!buffer || size == 0) return 0;
    buffer[0] = '\0';
    if (!heli.configured || heli.engineRuntime.empty()) return 0;

    const bmkhs::EngineRuntime& engine = heli.engineRuntime[0];
    const bmkhs::State& state = heli.state;
    const bmkhs::Input& input = heli.input;
    const double told = dcs.internalFuel.told + dcs.externalFuel.told;
    const auto lb = [](double kg) { return kg * KG_TO_LBS; };
    const double hub  = heli.simpleRotorRuntime.empty() ? 0.0 : heli.simpleRotorRuntime[0].hubHeight;
    //The guns' rounds by side, and what Core adds for them
    double roundsLeft  = 0.0;
    double roundsRight = 0.0;
    double ammoAdds    = 0.0;
    double partsMass   = 0.0;
    for (const bmkhs::DcsLoad& part : dcs.equipment) partsMass += part.mass;
    for (const bmkhs::DcsGun& gun : heli.dcsPack.guns) {
        (gun.arm.x < 0.0 ? roundsLeft : roundsRight) += dcs.rounds[gun.station];
        ammoAdds += dcs.ammo[gun.station].mass;
    }

    const int written = std::snprintf(buffer, static_cast<std::size_t>(size),
        "HELISIM\n"
        "Weight  %.0f kg  %.0f lb\n"
        "CG  %+.3f m fwd  %+.3f m right\n"
        "Aircraft, crew, stores  %.0f kg  %.0f lb\n"
        "Fuel main  %.0f kg  %.0f lb\n"
        "Fuel ext  %.0f kg  %.0f lb\n"
        "Rounds  %.0f left  %.0f right  adds %.0f kg\n"
        "Fitted parts  %.0f kg  %.0f lb\n"
        "Burn  %.0f lb/h%s\n"
        "TQ  %.1f   TOT  %.0f C\n"
        "NG  %.1f   NP  %.1f   NR  %.1f\n"
        "Speed  %.0f kt   GS  %.0f kt\n"
        "RALT  %.0f ft   Hub  %.0f ft   VS  %.0f fpm\n"
        "Pitch  %+.1f   Bank  %+.1f\n"
        "Slip  %+.1f   Ball  %+.3f g   Load  %.2f g\n"
        "Coll  %.3f   Pedal  %+.3f right\n"
        "Cyclic  %+.3f fwd   %+.3f left\n",
        heli.mass.gwt, lb(heli.mass.gwt),
        heli.sim.centerOfMass.y, heli.sim.centerOfMass.x,
        dcs.mass - told, lb(dcs.mass - told),
        dcs.internalFuel.mass, lb(dcs.internalFuel.mass),
        dcs.externalFuel.mass, lb(dcs.externalFuel.mass),
        roundsLeft, roundsRight, ammoAdds,
        partsMass, lb(partsMass),
        lb(engine.engFuelFlow) * 3600.0, dcs.fuelUnlimited ? "  UNLIMITED" : "",
        engine.engPctTq * 100.0, engine.engTgt,
        engine.engPctNg * 100.0, engine.engPctNp * 100.0, state.rtrRpm * 100.0,
        state.velModelSpace.y * MPS_TO_KNOTS, state.gndSpeed * MPS_TO_KNOTS,
        (state.radAlt - heli.dcsPack.originHeight) * METERS_TO_FEET, hub * METERS_TO_FEET, state.velClimb * MPS_TO_FPM,
        heli.sim.pitch, heli.sim.bank,
        state.aero_beta_deg, state.aero_beta_g, state.loadFactor.z,
        input.fltCtrlCollOut, input.fltCtrlYawOut,
        input.fltCtrlPitchOut, input.fltCtrlRollOut);
    return written < 0 ? 0 : std::min(static_cast<unsigned long long>(written), size - 1);
}
