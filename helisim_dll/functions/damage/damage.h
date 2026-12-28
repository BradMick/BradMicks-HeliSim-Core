#ifndef BMKHS_HELISIM_DLL_DAMAGE_H
#define BMKHS_HELISIM_DLL_DAMAGE_H

#include <optional>
#include <string>
#include <unordered_map>

namespace bmkhs {

struct Config;
struct Heli;

//What Core keeps of the aircraft's damage besides its hitpoints, which are the sim's
struct Damage {
    double gFatigue = 0.0;              //g-stress fatigue, 0..1
    bool shiftLocked = false;           //the main rotor's hitpoint held at 0.9, so the sim cannot turn the rotor
    double rtrLockDmg = 0.0;            //the main rotor's own damage while the lock has its hitpoint
    int engFailureResult = -1;          //useSystems = 0: the engine given the first fault, -1 until one is

    //repair - the hitpoints when they were last read, about once a second
    bool repairPending = false;
    double repairReadT = -1.0;          //s
    std::optional<std::unordered_map<std::string, double>> repairLastDmg;
    bool repairLastLocked = false;
};

double damageGet(const Heli& heli, const std::string& role, int index = -1);
int damageCount(const Heli& heli, const std::string& role);
void damageSet(Heli& heli, const std::string& role, double damage, int index = -1);
void damageVariables(Heli& heli, const Config& config);
void damageGStress(Heli& heli);
void repair(Heli& heli);

}

#endif
