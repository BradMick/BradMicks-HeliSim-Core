/* ----------------------------------------------------------------------------
Function: fuelUpdate

Description:
    Runs the fuel system for one frame and publishes the results.

    The work itself is split by concern:
      fuelTransfer     XFER pump between mains, transfer cells feeding them
      fuelLeak         damaged tanks draining
      fuelTransferAux  auxiliary tanks feeding the internal tanks

    A sim that owns the mass owns the fuel, as DCS does: nothing is done.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cctype>
#include <cmath>

#include "functions/fuel/fuel.hpp"

namespace bmkhs {

void fuelUpdate(Heli& heli) {
    if (heli.sim.massGiven) return;
    FuelFrame frame;
    frame.deltaTime = heli.state.deltaTime;
    if (frame.deltaTime <= 0.0) return;

    double maxTot = varNumber(heli, "bmkhs_maxTotFuelMass");
    if (maxTot <= 0.0) return;

    //The sim's fuel changed from outside (editor, trigger, refuel script): resync, so the simulation and
    //the engine agree from here on.
    if (std::abs(heli.sim.fuel - (varNumber(heli, "bmkhs_totFuelMass") / maxTot)) > 0.01) {
        fuelSet(heli);
        maxTot = varNumber(heli, "bmkhs_maxTotFuelMass");
    }

    const std::vector<FuelTank>& fuelTanks = heli.fuelTanks;
    const std::vector<AuxTank>& auxTanks   = heli.fuel.auxTanks;
    for (const FuelTank& tank : fuelTanks) {
        frame.fuelMass.push_back(varNumber(heli, tank.varName + "Mass"));
        frame.fuelMax.push_back(varNumber(heli, tank.varName + "Max"));
        frame.fuelLow.push_back(varNumber(heli, tank.varName + "Low"));
    }
    for (const AuxTank& tank : auxTanks) {
        frame.auxMass.push_back(varNumber(heli, tank.varName + "Mass"));
        frame.auxMax.push_back(varNumber(heli, tank.varName + "Max"));
        //Which aux switch groups are armed: bmkhs_<group>AuxOn for whatever groups the tanks declare
        if (!frame.groupOn.contains(tank.group)) frame.groupOn[tank.group] = varTrue(heli, "bmkhs_" + tank.group + "AuxOn");
    }
    //An armed aux tank with fuel left inhibits the transfer cells, so aux empties first.
    for (std::size_t i = 0; i < auxTanks.size(); ++i) {
        if (frame.groupOn[auxTanks[i].group] && frame.auxMass[i] > EXT_EMPTY_ADV_THRESH_KG) frame.auxArmed = true;
    }
    //Every declared flow flag starts the frame false; whatever moved fuel marks its own.
    for (const std::string& flag : heli.fuel.flowVars) frame.flowing[flag] = false;

    fuelTransfer(heli, frame);
    fuelLeak(heli, frame);
    const std::vector<bool> auxPresent = fuelTransferAux(heli, frame);

    //Each tank held to its capacity
    double tot = 0.0;
    for (std::size_t i = 0; i < fuelTanks.size(); ++i) {
        const double mass = std::min(std::max(0.0, frame.fuelMass[i]), frame.fuelMax[i]);
        varSet(heli, fuelTanks[i].varName + "Mass", mass);
        tot += mass;
    }
    for (std::size_t i = 0; i < auxTanks.size(); ++i) {
        frame.auxMass[i] = std::min(std::max(0.0, frame.auxMass[i]), frame.auxMax[i]);
        varSet(heli, auxTanks[i].varName + "Mass", frame.auxMass[i]);
        tot += frame.auxMass[i];
    }
    for (const auto& [flag, flows] : frame.flowing) varSet(heli, flag, flows);

    heli.fuelWrite = tot / maxTot;
    varSet(heli, "bmkhs_totFuelMass", tot);

    //The aircraft sets bmkhs_fuelPageOpen if it wants empty-tank advisories to re-arm only while the page is displayed.
    const bool fuelPageOpen = varTrue(heli, "bmkhs_fuelPageOpen");
    for (std::size_t i = 0; i < auxTanks.size(); ++i) {
        const std::string armed = auxTanks[i].varName + "EmptyArmed";
        if (!auxPresent[i] || frame.auxMass[i] >= EXT_EMPTY_ADV_THRESH_KG) {
            varSet(heli, armed, true);
        } else if (fuelPageOpen) {
            varSet(heli, armed, false);
        }
    }
}

}
