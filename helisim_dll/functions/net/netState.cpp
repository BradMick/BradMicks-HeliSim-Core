/* ----------------------------------------------------------------------------
Function: netState, netNamesMake

Description:
    What the owner of an aircraft sends every other machine, one list written
    and read alike: what a crew station shows, and what the next owner carries
    on from. netState.hpp's list, and with it every networked variable - the
    switches, the systems, the modes - at a bit for each that is on or off.

    netNamesMake lists the variables once, when the aircraft is set up, and makes
    a number from the lists. Two machines whose packs differ do not have the same
    one, and a packet is not read then.

Parameters:
    net  - The packet, being written or read [NetBits]
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/net/net.h"

#include "functions/core/core.h"

namespace bmkhs {

void netNamesMake(Heli& heli) {
    std::vector<std::string>& names = heli.netNames;
    names.clear();
    for (const BoundVar* bound : varBoundAll()) if (bound->networked) names.push_back(bound->name);
    for (const auto& [name, var] : heli.vars) if (var.networked) names.push_back(name);
    //A store's are first written at its first start
    for (const SystemStorage& store : heli.systems.sysStorage) if (!store.startedBy.empty()) names.push_back(store.startOkVar);
    for (std::string& name : names) for (char& c : name) c = varLower(c);
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());


    std::string all;
    all += std::to_string(heli.systems.sysCircuits.size()) + ";";
    for (const std::string& name : names) all += name + ";";
    all += std::to_string(heli.engineRuntime.size()) + "," + std::to_string(heli.simpleRotorRuntime.size()) + ","
        + std::to_string(heli.suspension.wheelCompression.size()) + "," + std::to_string(heli.rotorState.rotorCone.size())
        + "," + std::to_string(heli.rotorState.rotorFlap.size());
    for (const SimpleRotorRuntime& runtime : heli.simpleRotorRuntime) all += "," + std::to_string(runtime.bladeState.size());
    heli.netLayout = static_cast<std::uint32_t>(VarHash{}(all) & 0xffffu);
}

void netState(NetBits& net, Heli& heli) {
    //The air and the motion
    net.number(heli.environment.barAlt, -2000.0, 30000.0, 1.0);         //ft
    net.number(heli.environment.fat, -60.0, 67.0, 0.1);                 //deg C
    net.number(heli.state.radAlt, 0.0, 4000.0, 0.05);                   //m
    net.number(heli.environment.windSpeed, 0.0, 60.0, 0.1);             //m/s
    net.number(heli.environment.windDirFrom, 0.0, 360.0, 0.5);          //deg
    net.number(heli.mass.gwt, 0.0, 30000.0, 0.5);                       //kg
    net.number(heli.mass.cg, -10.0, 10.0, 0.001);                       //m
    net.number(heli.state.aero_beta_deg, -180.0, 180.0, 0.1);
    net.number(heli.state.aero_beta_g, -2.0, 2.0, 0.001);
    net.number(heli.state.aero_beta_g_prev, -2.0, 2.0, 0.001);
    net.number(heli.state.vel2D, 0.0, 200.0, 0.02);                     //m/s
    net.number(heli.state.gndSpeed, 0.0, 200.0, 0.02);
    net.vector(heli.state.velWorldSpaceFiltered, 160.0, 0.02);
    net.vector(heli.state.velWorldSpaceNoWindFiltered, 160.0, 0.02);
    net.vector(heli.state.velModelSpaceNoWindFiltered, 160.0, 0.02);
    net.vector(heli.state.loadFactor, 8.0, 0.01);
    net.truth(heli.rigidBody.rigidBodyActive);
    net.vector(heli.rigidBody.rigidBodyVel, 160.0, 0.005);
    net.vector(heli.rigidBody.rigidBodyAngVel, 5.0, 0.0005);            //rad/s

    //The controls
    net.number(heli.fmc.forceTrimPosPitch, -1.0, 1.0, 0.0005);
    net.number(heli.fmc.forceTrimPosRoll, -1.0, 1.0, 0.0005);
    net.number(heli.fmc.forceTrimPosYaw, -1.0, 1.0, 0.0005);
    net.number(heli.input.autoPedalHdg, -360.0, 360.0, 0.05);
    net.number(heli.input.collectiveOutput, 0.0, 1.0, 0.0002);
    //Where the stick, the pedals and the auto pedal's feet are: the next owner's start there, not from the middle
    for (double* v : {&heli.input.cyclicFwdAft, &heli.input.cyclicLeftRight, &heli.input.pedalLeftRight,
                      &heli.input.autoPedalPos, &heli.input.autoPedalTrim}) net.number(*v, -1.0, 1.0, 0.0005);
    net.truth(heli.input.autoPedalHdgSet);
    net.choice(heli.input.autoPedalRegime, 4);

    //What the attitude hold is holding: a spot on the map to a centimeter, a velocity, an attitude
    net.number(heli.fmc.attHoldDesiredPos.x, -10000.0, 100000.0, 0.01);
    net.number(heli.fmc.attHoldDesiredPos.y, -10000.0, 100000.0, 0.01);
    net.number(heli.fmc.attHoldDesiredPos.z, -100.0, 10000.0, 0.01);
    for (double& v : heli.fmc.attHoldDesiredVel) net.number(v, -160.0, 160.0, 0.005);
    for (double& v : heli.fmc.attHoldDesiredAtt) net.number(v, -180.0, 180.0, 0.01);
    //The attitude the keyboard's rate command is holding, so the next owner's keys take it from there
    for (RateCommand* rate : {&heli.input.rateCommandPitch, &heli.input.rateCommandRoll}) {
        net.truth(rate->on);
        net.number(rate->ref, -180.0, 180.0, 0.01);
    }

    //The engines
    for (EngineRuntime& e : heli.engineRuntime) {
        net.choice(e.engState, 3);
        net.choice(e.engPowerLeverState, 3);
        net.choice(e.engPrevLever, 3);
        net.truth(e.engClutch);
        net.number(e.engFreewheelGrip, 0.0, 1.0, 0.005);
        net.truth(e.engFailed);
        net.truth(e.engineOverspeed);
        net.truth(e.engOilPsiLow);
        net.truth(e.engChips);
        net.truth(e.lowOilPsiFailure);
        net.truth(e.engFuelAvail);
        net.whole(e.engFuelFlow);
        net.number(e.engPctNg, 0.0, 1.5, 0.0001);
        //Steady to the next owner's limiter, not come from nothing
        if (net.reading) { e.engNgPrev = e.engPctNg; e.engNgRate = 0.0; }
        net.number(e.engNp, 0.0, 1.5, 0.0001);
        net.number(e.engPctNp, 0.0, 1.5, 0.0001);
        net.number(e.engPctTq, 0.0, 2.5, 0.0005);
        net.whole(e.engOutputTq);
        net.number(e.engTgt, -60.0, 1500.0, 0.2);                       //deg C
        net.number(e.engOilPsi, 0.0, 200.0, 0.1);
        net.number(e.engOilHealth, 0.0, 1.0, 0.001);
        for (double& left : e.engLimitTimers) net.number(left, -1.0, 2000.0, 0.1);
        net.number(e.engTqTimer, -1.0, 2000.0, 0.1);
        net.number(e.engResidualHeat, 0.0, 4.0, 0.001);
        net.number(e.engLeverSched, 0.0, 4.0, 0.0005);
        net.number(e.engNpRef, -1.0, 2.0, 0.0005);
        net.number(e.engLimFuel, 0.0, 4.0, 0.0005);
        net.number(e.engMinFuel, 0.0, 4.0, 0.0005);
        net.whole(e.engIdleSince);                                      //mission times
        net.whole(e.engStarvedSince);
        net.number(e.engClutchSlip, 0.0, 2.0, 0.001);
        net.number(e.engSlipT, -1.0, 2.0, 0.005);
        net.number(e.engSlipWait, -1.0, 15.0, 0.02);
        net.number(e.engSlipDepth, 0.0, 1.0, 0.001);
        net.whole(e.pid_engine.integral);
        double error = e.pid_engine.prevError.value_or(0.0);
        net.whole(error);
        if (net.reading) e.pid_engine.prevError = error;
    }

    //The drivetrain and the rotors
    net.whole(heli.xmsnOutputRpm);
    net.number(heli.xmsnDeltaRpm, -500.0, 500.0, 0.02);
    for (SimpleRotorRuntime& r : heli.simpleRotorRuntime) {
        net.whole(r.reqEngTorque);
        net.whole(r.reqEngTorqueInstant);
        net.whole(r.rtrThrust);
        net.whole(r.rtrMoi);
        for (BladeState& blade : r.bladeState) {
            net.choice(blade.failureMode, 5);
            if (blade.failureMode != 0) net.number(blade.trackError, -1.0, 1.0, 0.005);
            else if (net.reading) blade.trackError = 0.0;
        }
    }
    //Where the BET rotor has its blades: every machine draws its own from these (fn_rotorBladeAngles)
    for (double& cone : heli.rotorState.rotorCone) net.number(cone, -20.0, 30.0, 0.02);                 //deg
    for (std::array<double, 4>& flap : heli.rotorState.rotorFlap) {
        net.number(flap[0], -0.5, 0.5, 0.0005);                         //rad
        net.number(flap[1], -0.5, 0.5, 0.0005);
        net.number(flap[2], -5.0, 5.0, 0.005);                          //rad/s
        net.number(flap[3], -5.0, 5.0, 0.005);
    }
    for (std::array<double, 3>& feather : heli.rotorState.rotorFeather) {
        for (double& pitch : feather) net.number(pitch, -60.0, 60.0, 0.05);     //deg
    }
    for (double& compression : heli.suspension.wheelCompression) net.number(compression, -1.0, 1.0, 0.002);

    //The structure
    net.number(heli.damage.gFatigue, 0.0, 1.0, 0.0005);
    net.truth(heli.damage.shiftLocked);
    net.number(heli.damage.rtrLockDmg, 0.0, 1.0, 0.005);
    std::vector<std::string> lost;
    for (const char* part : {"stabilator", "verticalFin", "tailboom"}) {
        bool gone = std::find(heli.partsLost.begin(), heli.partsLost.end(), part) != heli.partsLost.end();
        net.truth(gone);
        if (gone) lost.push_back(part);
    }
    if (net.reading && net.intact) heli.partsLost = lost;

    //What each circuit carries, in the order of their names
    std::vector<std::string> circuits;
    for (const auto& [name, value] : heli.systems.sysCircuits) circuits.push_back(name);
    std::sort(circuits.begin(), circuits.end());
    for (const std::string& name : circuits) {
        //A bus, a shaft or a level is a fraction. A pressure is over that, and goes whole
        net.number(heli.systems.sysCircuits[name], 0.0, 1.5, 0.0005);
    }

    //The switches, the systems and the modes. What kind each is goes ahead of it - a truth, by far the most, in one
    //bit - as a pack may write a number where a truth was
    for (const std::string& name : heli.netNames) {
        VarValue value    = varGet(heli, name);
        const bool known  = varHas(heli, name);
        bool isTruth      = known && std::holds_alternative<bool>(value);
        net.truth(isTruth);
        if (isTruth) {
            bool truth = varAsTrue(value);
            net.truth(truth);
            value = truth;
        } else {
            bool isNumber = known && std::holds_alternative<double>(value);
            net.truth(isNumber);
            if (isNumber) {
                //A position or a gauge in whole numbers under 4,096 is 12 bits, any other its whole float
                double number = varAsNumber(value);
                bool plain    = number >= 0.0 && number < 4096.0 && number == std::floor(number);
                net.truth(plain);
                if (plain) net.number(number, 0.0, 4095.0, 1.0);
                else net.whole(number);
                value = number;
            } else {
                bool isText = known && std::holds_alternative<std::string>(value);
                net.truth(isText);
                if (!isText) continue;          //not written yet, and it stays so
                std::string text = std::holds_alternative<std::string>(value) ? std::get<std::string>(value) : std::string();
                net.text(text);
                value = text;
            }
        }
        if (net.reading && net.intact) varSet(heli, name, value);
    }
}

}