/* ----------------------------------------------------------------------------
Function: engineVariables

Description:
    Loads the per-engine configuration and initialises engine state. Core loops
    over numEngines, so an aircraft declares as many engines as it has.

    Each engine becomes one Engine, its fields named for the config's own
    properties, so a knob is found the same way in a pack, here and wherever
    it is used. What it carries frame to frame is its EngineRuntime.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cstdio>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

void engineVariables(Heli& heli, const Config& config) {
    //Hitpoints declare the count when the airframe has them - that reading comes with the damage group.
    //numEngines is what an aircraft declaring none is counted by.
    const int numEngines = static_cast<int>(getNumber(config, "numEngines"));

    //Compressor map, the T700-701C - the default for any engine that declares no compressorMap[] of
    //its own. Ng / maxNg (corrected), PR / design, flow / design, efficiency, compressor turbine
    //expansion as ln(expansion) / ln(design PR).
    static const std::vector<std::array<double, 5>> compressorMap{
         {0.0000, 0.0588, 0.0000, 0.544, 0.0000}
        ,{0.0500, 0.0595, 0.0116, 0.544, 0.0037}
        ,{0.1000, 0.0618, 0.0329, 0.544, 0.0158}
        ,{0.1500, 0.0656, 0.0604, 0.544, 0.0348}
        ,{0.2000, 0.0712, 0.0930, 0.544, 0.0610}
        ,{0.2500, 0.0789, 0.1300, 0.544, 0.0938}
        ,{0.3000, 0.0891, 0.1709, 0.544, 0.1326}
        ,{0.3500, 0.1024, 0.2153, 0.544, 0.1770}
        ,{0.4000, 0.1194, 0.2631, 0.544, 0.2261}
        ,{0.4500, 0.1410, 0.3139, 0.544, 0.2792}
        ,{0.5000, 0.1683, 0.3676, 0.544, 0.3357}
        ,{0.5500, 0.2026, 0.4241, 0.544, 0.3949}
        ,{0.6000, 0.2456, 0.4833, 0.544, 0.4564}
        ,{0.6173, 0.2629, 0.5043, 0.544, 0.4781}
        ,{0.6768, 0.3329, 0.5891, 0.595, 0.4779}
        ,{0.7546, 0.4559, 0.7130, 0.642, 0.4882}
        ,{0.8125, 0.5971, 0.8152, 0.657, 0.5148}
        ,{0.8369, 0.6835, 0.8609, 0.654, 0.5372}
        ,{0.8592, 0.7712, 0.9043, 0.656, 0.5534}
        ,{0.8712, 0.8288, 0.9283, 0.652, 0.5670}
        ,{0.8772, 0.8571, 0.9413, 0.650, 0.5738}
        ,{0.9167, 1.0306, 1.0196, 0.653, 0.5938}
        ,{0.9500, 1.1766, 1.0855, 0.656, 0.6040}
        ,{1.0000, 1.3959, 1.1845, 0.659, 0.6112}
    };

    std::vector<Engine> engines;

    for (int i = 1; i <= numEngines; ++i) {
        char className[16];
        std::snprintf(className, sizeof(className), "Engine%02d", i);
        const Config& e = configPath(configPath(config, "Engines"), className);

        Engine engine;

        engine.designRpm   = getNumber(e, "designRpm");
        engine.npFly       = getNumber(e, "npFly");
        engine.maxFuelFlow = getNumber(e, "maxFuelFlow");
        engine.powerKw     = getNumber(e, "powerKw");
        engine.maxNg       = getNumber(e, "maxNg");
        engine.maxNp       = getNumber(e, "maxNp");

        engine.name       = getText(e, "name");
        engine.engineType = getText(e, "engineType");
        engine.damageRole = getText(e, "damageRole");

        const Config& compressor = configPath(e, "Compressor");
        engine.pressureRatio = getNumber(compressor, "pressureRatio");
        engine.massFlow      = getNumber(compressor, "massFlow");
        engine.inletDiameter = getNumber(compressor, "inletDiameter");
        engine.ramRecovery   = getNumber(compressor, "ramRecovery");
        engine.compDrag      = getNumber(compressor, "compDrag");
        engine.compDragFloor = getNumber(compressor, "compDragFloor");
        engine.lightOffNg    = getNumber(compressor, "lightOffNg");
        engine.selfSustNg    = getNumber(compressor, "selfSustNg");
        engine.idleNg        = getNumber(compressor, "idleNg");
        engine.ngLimitMax    = getNumber(compressor, "ngLimitMax");
        engine.ngLimitBase   = getNumber(compressor, "ngLimitBase");
        engine.ngLimitSlope  = getNumber(compressor, "ngLimitSlope");

        const Config& combustor = configPath(e, "Combustor");
        engine.fuelLhv             = getNumber(combustor, "fuelLhv");
        engine.combustorEfficiency = getNumber(combustor, "combustorEfficiency");
        engine.maxTgt              = getNumber(combustor, "maxTgt");
        engine.maxTgtSe            = getNumber(combustor, "maxTgtSe");
        engine.startTgt            = getNumber(combustor, "startTgt");
        engine.startMinTgt         = getNumber(combustor, "startMinTgt");
        engine.residualHeatGain    = getNumber(combustor, "residualHeatGain");

        const Config& compressorTurbine = configPath(e, "CompressorTurbine");
        engine.turbineEfficiency = getNumber(compressorTurbine, "turbineEfficiency");
        engine.spoolInertia      = getNumber(compressorTurbine, "spoolInertia");

        const Config& powerTurbine = configPath(e, "PowerTurbine");
        engine.ptEfficiency = getNumber(powerTurbine, "ptEfficiency");
        engine.ptInertia    = getNumber(powerTurbine, "ptInertia");
        engine.ptDrag       = getNumber(powerTurbine, "ptDrag");
        engine.ptDragFloor  = getNumber(powerTurbine, "ptDragFloor");

        const Config& governor = configPath(e, "Governor");
        engine.fuelIdle        = getNumber(governor, "fuelIdle");
        engine.fuelFly         = getNumber(governor, "fuelFly");
        engine.startFuelBase   = getNumber(governor, "startFuelBase");
        engine.ffwdGain        = getNumber(governor, "ffwdGain");
        engine.leverTravelTime = getNumber(governor, "leverTravelTime");
        engine.loadShareGain   = getNumber(governor, "loadShareGain");
        engine.pid             = configNumbers(getArray(governor, "pid"));

        //Ng fly-weight trip - maxNg unless declared; 0 for an engine without fly weights.
        engine.ngOvrspdProt = isNumber(e, "ngOvrspdProt") ? getNumber(e, "ngOvrspdProt") : engine.maxNg;
        //Np electrical overspeed trip - npOvrspdProt, or the older maxNp; 0 for none.
        engine.npOvrspdProt = isNumber(e, "npOvrspdProt") ? getNumber(e, "npOvrspdProt") : engine.maxNp;

        engine.damageRoleIndex = getNumber(e, "damageRoleIndex");

        if (engine.name.empty()) engine.name = "eng " + std::to_string(i);

        //Starter - air or electric, and what it needs available before the spool will turn.
        const Config& starter = configPath(e, "Starter");
        engine.starterType = getText(starter, "type");
        std::transform(engine.starterType.begin(), engine.starterType.end(), engine.starterType.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        engine.starterTorque = getNumber(starter, "torque");
        engine.motoringNg    = getNumber(starter, "motoringNg");
        engine.starterGates  = getArray(starter, "gate");

        //What the ECU needs to keep metering fuel. Declaring none means always powered.
        engine.governorGates = getArray(governor, "gate");

        engine.ngMin = getNumber(e, "ngMin");
        //Book limits. Oil {minimum, maximum}; the rest low to high {limit, seconds, divisor}.
        engine.oilPsiLimits = configNumbers(getArray(e, "oilPsiLimits"));
        engine.ngLimits     = configRows<3>(getArray(e, "ngLimits"));
        engine.npLimits     = configRows<3>(getArray(e, "npLimits"));
        engine.tqLimits     = configRows<3>(getArray(e, "tqLimits"));
        engine.tgtLimits    = configRows<3>(getArray(e, "tgtLimits"));
        engine.tqLimitsSe   = configRows<3>(getArray(e, "tqLimitsSe"));
        engine.tgtLimitsSe  = configRows<3>(getArray(e, "tgtLimitsSe"));

        //refTq is derived, never declared: Q = P / w from maximum continuous power at governed Np.
        engine.refTq = (engine.powerKw * 1000) / (engine.designRpm * engine.npFly * 0.10472);

        //The engine's own map if it declares one, Core's T700-701C if not.
        engine.compressorMap = configRows<5>(getArray(compressor, "compressorMap"));
        if (engine.compressorMap.empty()) engine.compressorMap = compressorMap;
        //Airflow trim by FAT, {FAT, multiplier} - the one table that dials the engine onto its charts.
        engine.airflowTable = configRows<2>(getArray(compressor, "airflowTable"));

        //The spool's torque scale: compressor power at Ng 1.0 on a standard day, untrimmed.
        const std::array<double, 5> map = mathLinearInterp(engine.compressorMap, 1.0 / engine.maxNg);
        const double prFrac   = map[1];
        const double flowFrac = map[2];
        const double eff      = map[3];
        const double pr = engine.pressureRatio * prFrac;
        const double t3 = GT_STD_TEMP_K * (1 + ((std::pow(pr, (GT_GAMMA_COLD - 1) / GT_GAMMA_COLD) - 1) / eff));
        engine.spoolUnitKw = engine.massFlow * flowFrac * GT_CP_COLD * (t3 - GT_STD_TEMP_K) / GT_SPOOL_UNIT_LOAD;

        //The starter gives its full torque until its power limit takes over, then power / Ng - it keeps
        //pushing, ever less, until selfSustNg. The power limit is solved so that power / Ng balances the
        //unfired spool's torque - the compressor net of what its turbine recovers - at motoringNg on a
        //standard day: where a crank with no fuel settles.
        const double motoringNg = std::max(engine.motoringNg, GT_NG_TORQUE_FLOOR);
        const Compressor motoring = gasTurbineCompressor(engine, motoringNg, 15, GT_STD_PRESSURE_KPA, 0);
        const double xh       = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;
        const double ctPowerM = std::max(motoring.mDot, 0.001) * GT_CP_HOT * engine.turbineEfficiency * motoring.t3
                              * (1 - std::pow(motoring.ctExpansion, -xh));
        engine.starterPower = (motoring.compPower - ctPowerM) / engine.spoolUnitKw;

        engines.push_back(std::move(engine));
    }

    heli.engines = std::move(engines);

    //A gate reads the controls and systems, which are not in the DLL yet - say so, once, for a pack that declares one.
    for (const Engine& engine : heli.engines) {
        if (!engine.starterGates.empty() || !engine.governorGates.empty()) {
            utilConfigError(heli, "[BMKHS] ENGINE: " + engine.name + " declares a starter or governor gate[]. The controls"
                " and systems that feed a gate are not in the DLL yet, so it does not hold.");
        }
    }

    //Everything starts OFF, with or without modelled systems - cold and dark, the levers OFF. They are
    //seeded once: a second config leaves the levers, the engine states and the cockpit's switches where they are.
    const std::vector<EngineRuntime> before = std::move(heli.engineRuntime);
    heli.engineRuntime.assign(heli.engines.size(), EngineRuntime{});
    for (std::size_t i = 0; i < heli.engines.size(); ++i) {
        const Engine& engine   = heli.engines[i];
        EngineRuntime& runtime = heli.engineRuntime[i];

        if (heli.engineInitialised && i < before.size()) {
            runtime.engPowerLeverState = before[i].engPowerLeverState;
            runtime.engState           = before[i].engState;
            runtime.engStartSwVal      = before[i].engStartSwVal;
            runtime.engPwrLvrVal       = before[i].engPwrLvrVal;
        }

        //Governor PID - one per engine, from that engine's own gains.
        const auto gain = [&engine](std::size_t k) { return (k < engine.pid.size()) ? engine.pid[k] : 0.0; };
        runtime.pid_engine = pidCreate(gain(0), gain(1), gain(2), gain(3));

        //TGT is state, so it starts at ambient.
        runtime.engTgt = heli.environment.fat;
        //Fuel the TGT and Ng limiters allow; wide open until one is near its limit.
        runtime.engLimFuel = engine.fuelFly;
    }
    //The engine switch is read once, on the first frame: on then, the aircraft was placed running.
    if (!heli.engineInitialised) heli.engFirstFrame = true;
    heli.engineInitialised = true;

    //The shaft reference the transmission and Nr read.
    if (!heli.engines.empty()) heli.engDesignRpm = heli.engines[0].designRpm;

    heli.isSingleEng = false;
}

}
