#ifndef BMKHS_HELISIM_DLL_CONTROLS_H
#define BMKHS_HELISIM_DLL_CONTROLS_H

#include "functions/config/config.h"

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace bmkhs {

struct Heli;

//One position of a control. Its index is the order declared. See controls.hpp for what each field means.
struct ControlPosition {
    std::string name;
    std::string flagVar;                //true while the control sits here
    double value = 0.0;
    bool springsBack = false;
    ConfigArray enabledBy;              //on top of the control's own
    ConfigArray inhibitedBy;
};

//A cockpit control the aircraft declares
struct Control {
    std::string variableName;
    std::string idxVar;                 //the position it sits in
    std::string valVar;                 //that position's value
    std::string onVar;                  //that value is not 0
    std::string gateWhyVar;             //the interlock that stopped its last throw, or empty
    int rest = 0;
    ConfigArray enabledBy;
    ConfigArray inhibitedBy;
    bool wraps = false;                 //a rotary
    bool networked = false;
    bool interlocked = false;           //it or a position has an interlock
    double steps = 1.0;                 //0 for a continuous control
    std::optional<std::vector<std::string>> crew;   //the seats that reach it, where declared
    std::optional<int> running;         //where it sits on an aircraft placed running, where declared
    std::vector<ControlPosition> positions;

    int held = -1;                      //a spring-back position held until the walk has read it
    bool queued = false;                //waiting in the systems' walk
};

//The aircraft's cockpit controls. controlsVariables loads and seeds them.
struct Controls {
    std::vector<Control> ctrlList;
    std::unordered_map<std::string, int> ctrlIndex;     //by variableName
};

void controlsVariables(Heli& heli, const Config& config);
void controlsUpdate(Heli& heli);
void controlsRelease(Heli& heli);
//Where a control is in ctrlList, or -1
int controlIndex(const Heli& heli, std::string_view name);
//A control's position now
int controlPosition(const Heli& heli, const Control& ctl);
bool control(Heli& heli, int index, int target);
bool controlAllowed(Heli& heli, int index, int pos, bool record = true);
void controlPublish(Heli& heli, const Control& ctl, int idx, int prevIdx, bool moved = true);
bool controlSet(Heli& heli, std::string_view name, int pos);
bool controlStep(Heli& heli, std::string_view name, int step);

}

#endif
