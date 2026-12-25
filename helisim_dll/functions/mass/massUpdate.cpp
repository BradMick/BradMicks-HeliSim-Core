/* ----------------------------------------------------------------------------
Function: massUpdate

Description:
    The aircraft's gross weight and centre of mass.

    Where the sim owns them, as DCS does, they are taken from it - massGiven.
    Otherwise what is aboard (Sim.load) and the fuel are totalled by the pack's
    tables, and the entry writes the result to the sim's aircraft.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/damage/gStress.hpp"

namespace bmkhs {

void massUpdate(Heli& heli) {
    if (heli.sim.massGiven) {
        massGiven(heli);
        return;
    }
    Mass& mass          = heli.mass;
    const SimLoad& load = heli.sim.load;
    const auto phase    = [](const std::vector<double>& phases, std::size_t i) { return i < phases.size() ? phases[i] : 0.0; };

    //The airframe as it comes, unless fitted equipment the aircraft declared says otherwise.
    double emptyMass  = mass.emptyMass;
    double emptyMomFs = mass.emptyMom;
    for (std::size_t i = 0; i < mass.emptyMassVariants.size(); ++i) {
        if (phase(load.emptyVariantPhase, i) == mass.emptyMassVariants[i].phase) {
            emptyMass  = mass.emptyMassVariants[i].mass;
            emptyMomFs = mass.emptyMassVariants[i].moment;
            break;
        }
    }

    double curMass = emptyMass;
    double latMom  = 0.0;
    double longMom = (emptyMass * mass.fsDatum) - emptyMomFs;
    const auto add = [&](double kg, const Vec3& arm) {
        curMass += kg;
        latMom  += kg * arm.x;
        longMom += kg * arm.y;
    };

    for (std::size_t i = 0; i < mass.seats.size(); ++i) {
        if (i < load.seatOccupied.size() && load.seatOccupied[i]) add(mass.seats[i].mass, mass.seats[i].arm);
    }

    //Fitted equipment - counts while its source is on the same side of 0.5 as installedPhase
    for (std::size_t i = 0; i < mass.equipment.size(); ++i) {
        const MassEquipment& part = mass.equipment[i];
        if ((phase(load.equipmentPhase, i) >= 0.5) == (part.installedPhase >= 0.5)) add(part.mass, part.arm);
    }

    //Internal fuel. Auxiliary tanks are counted with their wing station.
    for (const FuelTank& tank : heli.fuelTanks) {
        if (fuelTankFitted(heli, tank)) add(varNumber(heli, tank.varName + "Mass"), tank.declaredArm);
    }

    //Rounds carried in the airframe rather than on a pylon, every turret's
    for (const MassMagazine& magazine : mass.magazines) {
        double rounds = 0.0;
        for (const auto& [name, ammo] : load.magazines) if (massNameHas(name, magazine.match)) rounds += ammo;
        add(rounds * magazine.massPerRound, magazine.arm);
    }

    //Wing stations - launcher, remaining rounds, and external tank fuel.
    for (std::size_t i = 0; i < mass.stations.size(); ++i) add(massUpdateStation(heli, static_cast<int>(i) + 1), mass.stations[i].arm);

    //Fixed Test Gross Weight: the moments stay, as the SQF has it
    const double target = coreSettings().testGwt;
    if (target > 0.0 && mass.maxGrossMass > emptyMass) curMass = std::clamp(target, emptyMass, mass.maxGrossMass);
    if (curMass <= 0.0) {
        utilConfigError(heli, "[BMKHS] MASS CONFIG ERROR: the aircraft has no emptyMass, and nothing aboard. It has no weight.");
        return;
    }

    //Tail structure lost to g-stress
    const auto lost = [&heli](const char* part) { return std::find(heli.partsLost.begin(), heli.partsLost.end(), part) != heli.partsLost.end(); };
    const double cgShift = lost("tailboom") ? GSTRESS_CG_BOOM
        : (lost("verticalFin") ? GSTRESS_CG_FIN : 0.0) + (lost("stabilator") ? GSTRESS_CG_STAB : 0.0);

    const Vec3 datum = heli.frame.armaBoundingCenter;
    mass.gwt = curMass;
    mass.cg  = (longMom / curMass) + cgShift;
    heli.sim.mass         = curMass;
    heli.sim.centerOfMass = Vec3{(latMom / curMass) - datum.x, mass.cg - datum.y, -datum.z} + mass.comCorrection;
    heli.massWritten      = true;
}

}
