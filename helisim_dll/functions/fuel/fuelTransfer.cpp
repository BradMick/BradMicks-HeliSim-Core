/* ----------------------------------------------------------------------------
Function: fuelTransfer

Description:
    Moves fuel between the internal tanks: the XFER pump between the two mains,
    and any transfer cell gravity-feeding into them.

    The XFER mode names a destination main by its label, so nothing here means
    fore, aft, left or right. AUTO balances the two mains and needs bleed air
    (the APU or a running engine).

    A transfer cell is inhibited while any armed auxiliary tank still has fuel,
    so the aux tanks empty first.

Parameters:
    heli  - The helicopter [Heli]
    frame - The frame's fuel, its tanks' masses changed in place [FuelFrame]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/fuel/fuel.hpp"

namespace bmkhs {

void fuelTransfer(Heli& heli, FuelFrame& frame) {
    const Fuel& fuel = heli.fuel;
    std::vector<double>& mass = frame.fuelMass;

    //Two mains to balance between: A is the first, B the second
    if (fuel.mains.size() < 2) return;
    const int idxA = fuel.mains[0];
    const int idxB = fuel.mains[1];

    const double xferStep = XFER_RATE_KGS * frame.deltaTime;
    double massA      = mass[idxA];
    double massB      = mass[idxB];
    const double maxA = frame.fuelMax[idxA];
    const double maxB = frame.fuelMax[idxB];

    const auto isOn     = [](const EngineRuntime& engine) { return engine.engState == EngState::on; };
    const bool anyOn    = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(), isOn);
    const bool allOn    = std::all_of(heli.engineRuntime.begin(), heli.engineRuntime.end(), isOn);
    const bool airAvail = heli.systems.pneuAvail || anyOn;

    //The aircraft's XFER selection is the destination main. Anything that is not a destination or AUTO leaves the pump off.
    const std::string xferMode = varText(heli, "bmkhs_xferMode");
    bool doAToB = false;
    bool doBToA = false;
    if (configSameName(xferMode, "AUTO")) {
        if (airAvail) {
            const bool lowA    = massA < frame.fuelLow[idxA];
            const bool lowB    = massB < frame.fuelLow[idxB];
            const double leadB = massB - massA;
            const double leadA = massA - massB;

            //A bigger imbalance is tolerated when the source tank is still well filled.
            const bool bLeadEnough = leadB > (massB > AUTO_500_KG ? AUTO_SPLIT_100_KG : AUTO_SPLIT_50_KG);
            const bool aLeadEnough = leadA > (massA > AUTO_500_KG ? AUTO_SPLIT_100_KG : AUTO_SPLIT_50_KG);

            //Topping up A needs only one engine running; drawing A down needs all of them, so a single-engine
            //failure cannot strand fuel away from the surviving side.
            doBToA = anyOn && massA < AUTO_FILL_THRESH_KG && !lowB && massB > frame.fuelLow[idxA] && bLeadEnough
                  && leadB >= AUTO_SPLIT_STOP_KG && massA < (maxA - 0.1);
            doAToB = allOn && massB < AUTO_FILL_THRESH_KG && !lowA && massA > AUTO_MIN_SRC_KG && aLeadEnough
                  && leadA >= AUTO_SPLIT_STOP_KG;
        }
    } else {
        const auto label = std::find_if(fuel.xferDestinations.begin(), fuel.xferDestinations.end(),
            [&xferMode](const std::string& destination) { return configSameName(destination, xferMode); });
        const auto dest = label - fuel.xferDestinations.begin();
        if (label != fuel.xferDestinations.end() && dest == 1) doAToB = massA > xferStep && massB < maxB;
        if (label != fuel.xferDestinations.end() && dest == 0) doBToA = massB > xferStep && massA < maxA;
    }

    const auto markFlow = [&frame](const std::string& flag) { if (!flag.empty()) frame.flowing[flag] = true; };
    //The pump's flag is named for the main it fills
    const auto pumpFlag = [&fuel](std::size_t main) { return main < fuel.xferFlowVars.size() ? fuel.xferFlowVars[main] : std::string(); };

    if (doAToB) {
        const double amt = std::min({massA, xferStep, maxB - massB});
        if (amt > 0.0) {
            massA -= amt;
            massB += amt;
            markFlow(pumpFlag(1));
        }
    }
    if (doBToA) {
        const double amt = std::min({massB, xferStep, maxA - massA});
        if (amt > 0.0) {
            massB -= amt;
            massA += amt;
            markFlow(pumpFlag(0));
        }
    }
    mass[idxA] = massA;
    mass[idxB] = massB;

    //Transfer cells gravity-feed the tanks they declare, but only once the aux tanks are done.
    if (frame.auxArmed) return;
    for (const int cell : fuel.transfers) {
        const FuelTank& tank = heli.fuelTanks[cell];
        if (!varTrue(heli, tank.varName + "XferOn") || !varTrue(heli, tank.varName + "Installed")) continue;

        //A cell that declares no outputs feeds every main
        std::vector<FuelOutput> outputs = tank.outputs;
        if (outputs.empty()) for (const int main : fuel.mains) outputs.push_back({main, ""});
        for (const FuelOutput& output : outputs) {
            const double room = frame.fuelMax[output.tank] - mass[output.tank];
            if (mass[cell] > 0.0 && room > 0.0) {
                const double flow = std::min({xferStep, mass[cell], room});
                mass[cell]        -= flow;
                mass[output.tank] += flow;
                if (flow > 0.0) markFlow(output.flowVar);
            }
        }

        //Auto-shutoff once the cell is dry.
        if (mass[cell] <= 0.0) varSet(heli, tank.varName + "XferOn", false);
    }
}

}
