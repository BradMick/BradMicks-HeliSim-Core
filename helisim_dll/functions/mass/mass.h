#ifndef BMKHS_HELISIM_DLL_MASS_H
#define BMKHS_HELISIM_DLL_MASS_H

#include "functions/math/math.h"

#include <string>
#include <string_view>
#include <vector>

namespace bmkhs {

struct Config;
struct Heli;

//The pack's mass tables. Each arm is as the pack writes it, m.
struct MassEmptyVariant {
    std::string animation;
    double phase = 0.0;
    double mass = 0.0;
    double moment = 0.0;
};
struct MassSeat {
    Vec3 arm;
    double mass = 0.0;
};
struct MassStation {
    Vec3 arm;
    std::vector<int> pylons;        //counted from 1
};
struct MassMagazine {
    std::string match;
    Vec3 arm;
    double massPerRound = 0.0;
};
struct MassStore {
    std::string match;
    double launcherMass = 0.0;
    double massPerRound = 0.0;
    bool isTank = false;
};
struct MassEquipment {
    std::string animation;
    double installedPhase = 0.0;
    double mass = 0.0;
    Vec3 arm;
};

//The aircraft's weight and balance
struct Mass {
    double gwt = 0.0;       //gross weight, kg
    double cg = 0.0;        //centre of gravity along the aircraft's forward axis, m

    double fsDatum = 0.0;
    Vec3 comCorrection;
    double emptyMass = 0.0;         //kg
    double emptyMom = 0.0;
    double maxGrossMass = 0.0;      //kg
    std::vector<MassEmptyVariant> emptyMassVariants;    //the first that is fitted applies
    std::vector<MassSeat> seats;
    std::vector<MassStation> stations;
    std::vector<MassMagazine> magazines;
    std::vector<MassStore> stores;
    std::vector<MassEquipment> equipment;
};

void massVariables(Heli& heli, const Config& config);
void massUpdate(Heli& heli);
void massGiven(Heli& heli);
double massUpdateStation(const Heli& heli, int stationNo);
bool massNameHas(std::string_view name, std::string_view part);
const std::string& massPylonMagazine(const Heli& heli, int pylon);

}

#endif
