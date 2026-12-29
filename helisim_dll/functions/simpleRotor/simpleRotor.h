#ifndef BMKHS_HELISIM_DLL_SIMPLE_ROTOR_H
#define BMKHS_HELISIM_DLL_SIMPLE_ROTOR_H

#include "functions/config/config.h"
#include "functions/math/math.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//One rotor as its pack declares it. Each field carries the config's own property name.
struct SimpleRotor {
    //type and direction are named in the config, so nothing downstream assumes rotor 0 is
    //the main one or that every main turns the same way.
    int type = 0;                       //what the rotor is, as rotor.hpp numbers them; main when not declared
    int dir = 0;                        //CCW or CW, seen from above
    std::string damageRole;
    int position = -1;                  //where it sits in the control scheme, as rotor.hpp numbers them; -1 not declared

    double numBlades = 0.0;
    double mastLength = 0.0;            //m
    double gearRatio = 0.0;             //rotor to engine shaft
    double torqueTau = 0.0;             //s
    double bladeRadius = 0.0;           //m
    double bladeChord = 0.0;            //m
    double bladeMass = 0.0;             //kg, one blade
    double pitchFlapMin = 0.0;          //deg
    double pitchFlapMid = 0.0;
    double pitchFlapMax = 0.0;
    double rollFlapMin = 0.0;
    double rollFlapMid = 0.0;
    double rollFlapMax = 0.0;
    double coneAngle = 0.0;             //deg at full collective
    double gndEffValue = 0.0;
    double reacTqScalar = 0.0;
    double autoTorque = 0.0;            //per m/s of descent; per fpm in the pack
    double tandemPitchLiftCoef = 0.0;
    double tandemYawLiftCoef = 0.0;
    double lctTime = 0.0;               //s
    //The turn rates the tables were tuned to, deg/s - pitch and roll a main rotor's, yaw a tail's - and what a held key asks
    double pitchRate = 0.0;
    double rollRate = 0.0;
    double yawRate = 0.0;

    Vec3 pivot;                         //hub position, m
    std::array<double, 3> rotation{};   //disc orientation, {pitch, roll, yaw} in deg
    //Optional - shapes the control's response between the table's rows, {control, table key}
    std::vector<std::array<double, 2>> controlMap;
    //Optional - {in-plane airspeed m/s, share of the torque on the airframe over the radius}: a side force to the retreating side. kt in the pack
    std::vector<std::array<double, 2>> sideForceCorrection;

    double vne = 0.0;                   //never-exceed speed, m/s; 180 kts when not declared

    //Rows are the control axis that loads this rotor, columns the airspeeds, m/s - kt in the pack
    InterpGrid liftCoefTable;
    InterpGrid dragCoefTable;
    //The cyclic's, rows the collective, columns the airspeeds, m/s, a grid a side: {-1 stick, +1 stick} - main rotors only
    std::array<InterpGrid, 2> rollLiftCoefTable;
    std::array<InterpGrid, 2> pitchLiftCoefTable;

    //LCT schedule - tandem only, optional
    InterpGrid lctSchedule;
    double lctStroke = 0.0;             //the actuator's full travel
};

//One main rotor blade's damage
struct BladeState {
    int failureMode = 0;                //as gStress.hpp numbers them; BLADE_OK is sound
    double trackError = 0.0;
};

//What one rotor carries frame to frame - its slot in each of the SQF's per-rotor arrays.
//simpleRotorVariables seeds it.
struct SimpleRotorRuntime {
    double reqEngTorque = 0.0;          //what it asks of the engines, at their shaft, Nm
    double reqEngTorqueInstant = 0.0;   //the same this frame, before its filter, Nm
    double rtrThrust = 0.0;             //N
    double rtrMoi = 0.0;                //kg m2 at the rotor
    double rtrAzimuth = 0.0;            //deg
    double rtrImbalance = 0.0;          //N
    std::vector<BladeState> bladeState; //per blade, main rotors only
    std::optional<double> lctPos;       //where the LCT actuator is, deg; none until its first frame
    double rpm = 0.0;                   //what it turned at this frame - kept for coreRotorRpm, C++ only
    double hubHeight = 0.0;             //its hub's height over what is under the aircraft, m - for dcsDebugWatch, C++ only
};

//What the controls ask of one rotor
struct SimpleRotorControls {
    double pitchOutput = 0.0;
    double rollOutput = 0.0;
    double collOutput = 0.0;
    //Tandem only - the rotor applies these through tandemPitchLiftCoef and tandemYawLiftCoef.
    double tandemPitchOutput = 0.0;
    double tandemYawOutput = 0.0;
    double lctOutput = 0.0;             //LCT, deg of longitudinal cyclic - the tandem's
};

//One blade's lift coefficient change from the controls
struct LiftCoefDelta {
    double rollLiftCoef = 0.0;
    double pitchLiftCoef = 0.0;
};

void simpleRotorVariables(Heli& heli, const Config& config);
void simpleRotorUpdate(Heli& heli);
void simpleRotor(Heli& heli, int rotorIndex, const SimpleRotor& rotor, bool destroyed);
SimpleRotorControls simpleRotorControl(Heli& heli, int rotorIndex, const SimpleRotor& rotor);
LiftCoefDelta simpleRotorGetLiftCoefDelta(const Heli& heli, const SimpleRotor& rotor, double psi,
    const SimpleRotorControls& controls, double rollLift, double pitchLift);
void simpleRotorTorque(Heli& heli, int rotorIndex, double rotorTorque, double gearRatio, double numBlades,
    double bladeMass, double bladeRadius, double torqueTau, double deltaTime, bool destroyed);

}

#endif
