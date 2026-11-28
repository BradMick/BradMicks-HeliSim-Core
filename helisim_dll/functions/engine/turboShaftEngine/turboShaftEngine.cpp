/* ----------------------------------------------------------------------------
Function: turboShaftEngine

Description:
    One turboshaft engine, one frame. Wires the modules together and owns the
    call order: starter -> compressor -> governor -> combustor -> compressor
    turbine -> power turbine.

    Every state flag comes from the Ng at the TOP of the frame, before anything
    updates it.

Parameters:
    heli   - The helicopter [Heli]
    index  - Which engine [Number]
    engine - That engine's config [Engine]

Returns:
    Nothing. Publishes this engine's EngineRuntime.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

void turboShaftEngine(Heli& heli, int index, const Engine& engine) {
    EngineRuntime& runtime = heli.engineRuntime[index];

    const double deltaTime = heli.state.deltaTime;
    const double fat       = heli.environment.fat;
    //Ambient pressure, kPa - the inlet the compressor starts from. The environment's is in hPa.
    const double p2        = heli.environment.pressure * 0.1;
    const double velY      = heli.state.velModelSpace.y;

    const double ng     = runtime.engPctNg;
    const double np     = runtime.engNp;
    double tgt          = runtime.engTgt;
    double residualHeat = runtime.engResidualHeat;

    const EngPowerLeverState lever = runtime.engPowerLeverState;

    //The lever position is when the pilot commits, so this samples the TGT they saw. It fades
    //out on Ng in the hot section, because the spool rising IS the hot section purging.
    if (runtime.engPrevLever == EngPowerLeverState::off && lever != EngPowerLeverState::off) {
        residualHeat = 1.0 + (engine.residualHeatGain * tgt);
        runtime.engResidualHeat = residualHeat;
    }
    runtime.engPrevLever = lever;

    //Ng fly weights (ngOvrspdProt, where fitted) and the Np electrical trip. Both cut fuel; a repair is what resets them.
    bool tripped = runtime.engineOverspeed;
    if (!tripped && ((engine.ngOvrspdProt > 0 && ng >= engine.ngOvrspdProt) || (engine.npOvrspdProt > 0 && np >= engine.npOvrspdProt))) {
        tripped = true;
        runtime.engineOverspeed = true;
    }

    //The lever check is required - without it fuel keeps burning after shutdown.
    const bool running = ng > engine.lightOffNg && lever != EngPowerLeverState::off && runtime.engFuelAvail
        && !tripped && !runtime.engFailed;

    const double starterTq = gasTurbineStarter(heli, index, engine, ng);
    const bool cranking    = starterTq > 0.0;
    const bool spooling    = !running && !cranking;

    //The compressor reads only the spool and the air, so it runs first - the governor schedules on its corrected Ng.
    const Compressor compressor = gasTurbineCompressor(engine, ng, fat, p2, velY);

    double fuelCmd = engineGovernor(heli, index, engine, ng, compressor.nc, np, tgt, lever, fat, deltaTime).fuelCmd;

    //Below FLY the fuel control meters open loop, in corrected fuel flow - the inlet's pressure over
    //standard (P3 / PR), times root theta - on corrected Ng, with the air the engine passes
    //(airflowTable). The start and ground idle then run the same corrected line on any day: idle
    //holds its corrected Ng, a little higher on a hot day as a real engine's does. A standard day
    //meters as scheduled. FLY is governed on Np and held by its limiters, so it meters as commanded.
    if (lever != EngPowerLeverState::fly) {
        const double airflow = mathLinearInterp(engine.airflowTable, fat)[1];
        fuelCmd = fuelCmd * ((compressor.p3 / compressor.pr) / GT_STD_PRESSURE_KPA) * std::sqrt(compressor.theta) * airflow;
    }

    const double t4 = gasTurbineCombustor(engine, compressor.t3, compressor.mDot, fuelCmd, running);

    const CompressorTurbine compressorTurbine = gasTurbineCompressorTurbine(engine, ng, tgt, t4, compressor.p3,
        compressor.mDot, compressor.compPower, compressor.ctExpansion, starterTq, residualHeat, fat, velY,
        running, spooling, deltaTime);
    tgt = compressorTurbine.tgt;

    //The rotor, as a fraction of governed Np - the only place real rpm meets the engine.
    const double nrFrac = heli.xmsnOutputRpm / (engine.npFly * engine.designRpm);

    const PowerTurbine powerTurbine = turboShaftPowerTurbine(engine, compressorTurbine.t45, compressorTurbine.p45, p2,
        compressor.mDot, running, np, nrFrac, deltaTime);

    //A slipping clutch passes less, and grabs back - what the rotor gets and the gauge reads.
    const double tqOut = powerTurbine.shaftTq * runtime.engClutchSlip;

    runtime.engPctNg    = compressorTurbine.ng;
    runtime.engTgt      = tgt;
    runtime.engOutputTq = tqOut;

    //The gauge reads what passes through the freewheel. A released turbine drives nothing, whatever gas
    //holds its Np; a rotor needing less than that is driven in pulses, so the grip is taken over time.
    const double grip = utilSmooth(runtime.engFreewheelGrip, powerTurbine.clutch ? 1.0 : 0.0, deltaTime, GT_FREEWHEEL_GRIP_TIME);
    runtime.engFreewheelGrip = grip;
    runtime.engPctTq         = (tqOut * grip) / engine.refTq;

    runtime.engNp     = powerTurbine.np;
    runtime.engClutch = powerTurbine.clutch;

    //The gauge reads Np against designRpm, so governed Np shows 101% where npFly is 1.01.
    runtime.engPctNp    = powerTurbine.np * engine.npFly;
    runtime.engFuelFlow = fuelCmd * engine.maxFuelFlow;

    //The pump is on the gas generator shaft, so pressure rises during a start before the engine
    //makes any torque - which is why this comes from Ng and not from torque.
    runtime.engOilPsi = std::max(compressorTurbine.ng * GT_OIL_PSI_SCALE * runtime.engOilHealth, 0.0);
}

}
