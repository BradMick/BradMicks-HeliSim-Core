#ifndef BMKHS_HELISIM_DLL_ROTOR_H
#define BMKHS_HELISIM_DLL_ROTOR_H

#include "functions/airfoil/airfoil.h"
#include "functions/config/config.h"
#include "functions/math/math.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//A strip of a blade, cut once at start (rotorVariables)
struct BladeElement {
    double radius = 0.0;                //where its lift acts, from the mast, m
    double chord = 0.0;                 //m
    double twist = 0.0;                 //the blade's twist there, deg
    //Its part of the blade in the span, in that squared and in that cubed: the air's speed squared summed along it takes all three, its ring of
    //the disc the second
    double span = 0.0, spanSquared = 0.0, spanCubed = 0.0;
};

//One blade element rotor as its pack declares it, a class in helisim_rotor.hpp's Rotors
struct Rotor {
    Vec3 pivot;                         //m
    std::array<double, 3> rotation{};   //disc orientation, {pitch, roll, yaw} in deg
    int type = 0;                       //MAIN or TAIL
    int dir = 0;                        //CCW or CW, seen from above
    int numBlades = 0;
    std::vector<BladeElement> elements; //numElements of them, root to tip
    double mastLength = 0.0;            //m
    double gearRatio = 0.0;             //rotor to engine shaft
    double delta3 = 0.0;                //pitch-flap coupling
    std::string airfoil;                //its section's name
    double bladeRadius = 0.0;           //m
    double bladeChord = 0.0;            //m
    double bladeRootAngle = 0.0;        //deg
    double bladeTwist = 0.0;            //deg
    double bladeMass = 0.0;             //kg, one blade
    double hingeOffsetRatio = 0.0;      //the flap hinge's distance from the mast over bladeRadius
    double droopAngle = 0.0;            //the droop stop below flat, deg
    double vne = 0.0;                   //never-exceed speed, m/s; 180 kt when not declared
    //The turn rates a held key asks, deg/s - pitch and roll a main rotor's, yaw a tail's
    double pitchRate = 0.0;
    double rollRate = 0.0;
    double yawRate = 0.0;
    //Blade pitch ranges, deg - a push rod, straight from min to max
    double pitchMin = 0.0, pitchMax = 0.0;
    double rollMin = 0.0, rollMax = 0.0;     //left -, right +
    double collMin = 0.0, collMax = 0.0;
    std::string damageRole;
    double finArea = 0.0;               //a tail rotor's: the vertical fins' in its air, m2
    //A main rotor's alone, all optional
    double groundEffect = 0.0;          //how strong the ground is under it; 0 for none
    std::vector<std::array<double, 2>> torqueCorrection;    //{airspeed m/s, times its torque}; kt in the pack
    std::vector<std::array<double, 2>> sideForceCorrection; //{airspeed m/s, share of its torque over its radius}; kt in the pack
    std::optional<double> sideForceHeight;                  //where that force acts, m up in model space; without it, it does not roll the aircraft
};

//One main rotor blade's damage
struct BladeState {
    int failureMode = 0;                //as gStress.hpp numbers them; BLADE_OK is sound
    double trackError = 0.0;
};

//What the drivetrain, the gauges and the damage read of one rotor - its slot in each of the SQF's per-rotor arrays
struct RotorRuntime {
    double reqEngTorque = 0.0;          //what it asks of the engines, at their shaft, Nm
    double reqEngTorqueInstant = 0.0;   //the same this frame, before its filter, Nm
    double rtrThrust = 0.0;             //N
    double thrustPerDeg = 0.0;          //what a degree more collective adds to it, N, its induced flow settled
    double rtrMoi = 0.0;                //kg m2 at the rotor
    double rtrAzimuth = 0.0;            //deg
    double rtrImbalance = 0.0;          //N
    std::vector<BladeState> bladeState; //per blade, main rotors only
    double rpm = 0.0;                   //what it turned at this frame - kept for coreRotorRpm, C++ only
    double hubHeight = 0.0;             //its hub's height over what is under the aircraft, m - for dcsDebugWatch, C++ only
};

//What the blades carry frame to frame. Each is the SQF's array of the same name, one entry to a rotor
struct RotorState {
    std::vector<double> rotorCone;                          //deg
    std::vector<double> rotorConeRate;                      //rad/s
    std::vector<std::array<double, 4>> rotorFlap;           //{tail up, advancing side up} rad, and their rates, rad/s
    std::vector<std::array<double, 3>> rotorFeather;        //blade pitch at 75% radius, deg: {mean, fore and aft cyclic, lateral cyclic}
    std::vector<std::vector<double>> rotorInducedFlow;      //m/s, each blade, the mean over its part of the disc
    std::vector<std::vector<double>> rotorElementFlow;      //m/s, each blade's elements, one blade after another
    std::vector<std::vector<double>> rotorFlapMoment;       //each blade's lift about its hinge, Nm
    std::vector<std::vector<double>> rotorBladeAzimuth;     //deg, where each was worked out
    std::vector<double> rotorReactionTorque;                //Nm about the mast, last frame's
};

//Blade pitch from the controls, deg
struct RotorFeather {
    double pitch = 0.0;
    double roll = 0.0;
    double coll = 0.0;
};

struct RotorCone {
    double angle = 0.0;                 //deg, + up
    double rate = 0.0;                  //rad/s
};

//What damage leaves of a rotor, and of each of its blades
struct BladeDamage {
    double liftScale = 1.0;
    bool linked = true;                 //its pitch link holds
    bool attached = true;
};

struct RotorDamage {
    bool destroyed = false;
    std::vector<BladeDamage> blades;
};

//The disc's tilt: {tail up, advancing side up}, their rates, and what the moving blades add to the pull at their hinges
struct RotorFlapping {
    double flapCos = 0.0, flapSin = 0.0;    //deg
    double cosRate = 0.0, sinRate = 0.0;    //rad/s
    double pullCos = 0.0, pullSin = 0.0;    //N
};

//One blade, this frame
struct RotorBlade {
    int index = 0;
    Vec3 hingePos;                      //its flap hinge, model space, m
    double hinge = 0.0;                 //the hinge's distance from the mast, m
    double flapRate = 0.0;              //rad/s, + up
    double hingePull = 0.0;             //what its own motion adds to the pull at its hinge, N
    Vec3 dir;                           //out along the blade, flapped
    Vec3 up;                            //its normal, flapped
    Vec3 travelDir;                     //the way it travels
    //The blade's own speed along the mast, m/s, + up: at its hinge, and what each m out from there adds
    double riseAtHinge = 0.0, risePerM = 0.0;
    double flapAngle = 0.0;             //rad, + up
    double flapAccel = 0.0;             //rad/s2
    //How fast its pitch, rad/s, the air along its travel, m/s2, and its own speed along the mast at the hinge and by each m out change
    double pitchRate = 0.0, alongRate = 0.0, riseRate = 0.0, risePerMRate = 0.0;
    double outward = 0.0;               //the air's speed in along it, m/s
    double psi = 0.0;                   //azimuth, deg: 0 tail, 90 the advancing side
    double ground = 1.0;                //what of the ideal induced flow it meets: the ground takes some away, the losses add
    double torqueScale = 1.0;           //the pack's torque correction at this airspeed
    double momentum = 0.0;              //what its own momentum adds to its torque about the mast, Nm
    double liftScale = 1.0;             //what damage leaves of its lift
    double finBlockage = 1.0;           //what the fin in its air leaves of its push on the aircraft
    bool linked = true;                 //its pitch link holds
};

//A blade's inflow, solved, and its section at the angle that leaves
struct InducedFlow {
    double flow = 0.0;                  //through the disc, m/s, + down
    AirfoilCoefs coefs;
};

//A section's coefficients in yawed flow, and the angle from no lift its lift is read for, deg, and how fast that goes with its own
struct YawedCoefs {
    AirfoilCoefs coefs;
    double liftAngle = 0.0, liftAngleSlope = 1.0;
};

//What an element makes, what a blade's make together, and what a blade gives the rotor
struct BladeLoad {
    double thrust = 0.0;                //N
    double torque = 0.0;                //Nm about the mast
    double thrustPerDeg = 0.0;          //what a degree more collective adds to the thrust, N, the induced flow it draws settled
    double flapMoment = 0.0;            //about its hinge, Nm
};

//The disc's air, the same for every element of a blade
struct BladeAir {
    double climb = 0.0;                 //the disc's speed along the mast, m/s, + up
    double forward = 0.0;               //its speed in its own plane, m/s
    double along = 0.0;                 //the blade's share of that, m/s, + advancing
    double tipSpeed = 0.0;              //m/s
    double sound = 0.0;                 //m/s
};

void rotorVariables(Heli& heli, const Config& config);
void rotorUpdate(Heli& heli);
void rotor(Heli& heli, int rotorIndex, const Rotor& rotor);
RotorDamage rotorDamageSolver(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, const Vec3& pos, const Vec3& rVec,
    const Vec3& uVec, double azimuth);
RotorFeather rotorControl(const Heli& heli, const Rotor& rotor);
RotorCone rotorConeDynamics(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, double hinge);
RotorFlapping rotorFlapDynamics(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, double hinge, bool onStop,
    const Vec3& rVec, const Vec3& fVec);
BladeLoad rotorBlade(Heli& heli, int rotorIndex, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const Vec3& uVec, double omega, const RotorFeather& feather);
BladeLoad rotorBladeElementGroup(Heli& heli, int rotorIndex, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const BladeAir& air, double omega, double theta);
BladeLoad rotorBladeElement(const Heli& heli, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const BladeElement& element, const BladeAir& air, double omega, double theta, double& inducedFlow);
void rotorBladeAddForce(Heli& heli, int rotorIndex, const Rotor& rotor, const RotorBlade& blade, const BladeLoad& load);
double rotorGroundEffectSolver(Heli& heli, int rotorIndex, const Rotor& rotor, const Vec3& pos, double V_fwd);
double rotorFinBlockageSolver(const Rotor& rotor, double speed);
double rotorInducedLossSolver(const Heli& heli, int rotorIndex, double ground, double V_fwd);
double rotorMomentumSolver(const Heli& heli, const Rotor& rotor, double omega, double hinge, const RotorCone& cone,
    const RotorFlapping& flap, const Vec3& rVec, const Vec3& fVec);
InducedFlow rotorInducedFlowSolver(double& inducedFlow, double theta, double V_climb, double V_fwd, double bladeVel, double v,
    double k, const Airfoil& airfoil, double mach, double ground, double lag, double cosYaw);
YawedCoefs rotorYawedFlowSolver(const Airfoil& airfoil, double aoa, double lag, double mach, double cosYaw);
double rotorDynamicStallSolver(double aoa, double rate, double chord, double v, double mach);
std::array<InterpGrid, 2> rotorWakeTables(Heli& heli, const Config& surface);
Vec3 rotorWakeSolver(const Heli& heli, const InterpGrid& down, const InterpGrid& aft);

}

#endif
