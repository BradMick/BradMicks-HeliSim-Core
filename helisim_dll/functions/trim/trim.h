#ifndef BMKHS_HELISIM_DLL_TRIM_H
#define BMKHS_HELISIM_DLL_TRIM_H

#include "functions/config/config.h"
#include "functions/math/math.h"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace bmkhs {

struct Heli;
struct RotorState;

//Beep trim as the pack declares it - class Beep
struct TrimBeep {
    ConfigArray gate;
    std::array<double, 2> rate{};       //{pitch, roll} trim travel a second held
};

//A beep switch held
struct TrimBeepHeld {
    std::size_t axis = 0;               //0 pitch, 1 roll
    double sign = 0.0;                  //1 forward / left, -1 backward / right
    double pressed = 0.0;               //mission time, s
    bool onFd = false;                  //pressed on a flight director target
};

//The trim: force trim, and beep trim where the pack declares it. trimVariables seeds it.
struct Trim {
    std::optional<TrimBeep> beep;
    std::map<std::string, TrimBeepHeld, std::less<>> trimBeepHeld;  //by the action's name
    //The beep's travel this frame, {pitch, roll}: the stick's, for the holds; a director target's
    std::array<double, 2> trimBeepDelta{};
    std::array<double, 2> trimBeepFd{};
    bool trimOn = true;                 //the trim switch as trimUpdate last saw it
    bool trimSolving = false;           //a trim solve's run of the flight model, on its copy of the aircraft
};

//The controls the trim solve finds: {collective, cyclic pitch trim, cyclic roll trim, pedal trim}, the
//stick and pedals centred on their trim
using TrimControls = std::array<double, 4>;

//The flight model's forces at a trim's controls - model space: force, N; its moment about the center of mass, N m -
//and the engines' torque they take
struct TrimForces {
    Vec3 force;
    Vec3 moment;
    double torque = 0.0;                //the running engines' share of their 100% torque
    std::vector<double> rotorTq;        //each rotor's demand at the engine shaft, Nm
    double stabilatorPosition = 0.0;    //where its schedule has it at these controls, deg
};

//What the trim solve found
struct TrimSolution {
    TrimControls controls{};
    double torque = 0.0;                //the running engines' share of their 100% torque
    bool trimmed = false;               //balanced, no control at its stop
    std::vector<double> rotorTq;        //each rotor's demand at the engine shaft, Nm
    double stabilatorPosition = 0.0;    //deg
};

//What the controls of an aircraft placed running take - engineSeedLoad settles the engines at it
struct TrimLoad {
    double torque = 0.0;                //the running engines' share of their 100% torque
    std::vector<double> rotorTq;        //each rotor's demand at the engine shaft, Nm
};

void trimVariables(Heli& heli, const Config& config);
void trimUpdate(Heli& heli);
void trimBeepKey(Heli& heli, std::string_view name, std::size_t axis, double sign, bool state);
void trimSeedVelocity(Heli& heli, const Vec3& velocity);
void trimForceHold(Heli& heli);
void trimForceRelease(Heli& heli);
void trimForceReset(Heli& heli);
void trimForceSet(Heli& heli);
//settled: the rotors' state to settle them from at the controls, and where they end up; none, one run from where they are
TrimForces trimForces(const Heli& heli, const TrimControls& controls, RotorState* settled = nullptr);
TrimSolution trimSolve(const Heli& heli, RotorState& settled, std::optional<double> collective = std::nullopt);
TrimLoad trimSeedRunning(Heli& heli);

}

#endif
