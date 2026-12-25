#ifndef BMKHS_HELISIM_DLL_SUSPENSION_H
#define BMKHS_HELISIM_DLL_SUSPENSION_H

#include "functions/math/math.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace bmkhs {

struct Config;
struct Heli;

//Where the wheels hold a parked aircraft
struct SuspHeldPose {
    Vec3 posWorld;                              //its model center, ASL, m
    Vec3 vectorDir;
    Vec3 vectorUp;
};

//One wheel as the pack declares it - class Wheels - and where its animations were last put
struct Wheel {
    std::string name;
    Vec3 position;                              //at static compression, the frame Core flies in, m
    Vec3 extended;                              //at full extension
    Vec3 stroke;                                //from full extension to static
    double sag = 0.0;                           //its vertical part, m
    double radius = 0.0;                        //m
    bool castors = false;
    bool braked = false;
    std::string lockControl;                    //the control that locks its swivel, "" for none
    std::string animationSource;                //the swivel's animation, "" for none
    std::string compressionSource;              //the strut's

    //For the entry to animate when they change: only on a visible move, as it goes to every machine
    double castorAnimated = 0.0;                //deg, clockwise from above
    double strokeAnimated = -1.0;               //of sag: 0 at full extension, 1 at static; below 0, never set
};

//The static load split: the wheels' centroid and the inverse of their spread about it
struct WheelLoadFit {
    double midX = 0.0;
    double midY = 0.0;
    double ixx = 0.0;
    double ixy = 0.0;
    double iyy = 0.0;
};

//What one wheel did this frame
struct WheelResult {
    double compression = -1.0;                  //m; -1 off the ground
    double normal = 0.0;                        //N
    double velSide = 0.0;                       //m/s
    double velRoll = 0.0;
    double angle = 0.0;                         //deg
};

//The wheels. suspensionVariables seeds it; an aircraft that declares none has none.
struct Suspension {
    int numWheels = 0;
    std::vector<Wheel> wheels;                  //in the order declared
    int wheelWow = -1;                          //the squat-switch wheel, or -1 for any wheel

    double muRoll = 0.0;
    double muBrake = 0.0;
    double muSide = 0.0;
    double muCastorFree = 0.0;
    double muCastorLocked = 0.0;
    double castorTrail = 0.0;                   //m
    double castorPinAngle = 0.0;                //deg
    std::string brakeControl;                   //the parking brake's control, "" for none
    std::string weightOnWheels;                 //the squat switch's wheel, by name

    WheelLoadFit wheelLoadFit;
    Vec3 wheelPlaneNormal;                      //of the wheel bottoms, model space

    //Per wheel
    std::vector<double> wheelCompression;       //-1 off the ground
    std::vector<std::array<double, 2>> wheelGripBend;   //{across, along}, m
    std::vector<double> wheelCastorAngle;       //deg, clockwise from above
    std::vector<bool> wheelCastorPinned;

    //The aircraft
    std::optional<SuspHeldPose> suspHeldPose;   //none while the wheels are not holding it
    double suspRestTime = 0.0;                  //s at rest
    bool suspPlaced = false;                    //sat on its wheels, or found not to need it
    double suspLoadSteady = -1.0;               //s of steady frames while loading in; below 0, done
    double suspLoadUntil = 0.0;                 //mission time loading in ends at the latest, s
    double suspSleepMass = 0.0;                 //its mass when it was last put to rest, kg
    double suspHeldLogged = -10.0;

    //For the entry to write to the sim's aircraft this frame, after any force
    bool suspWritten = false;                   //held at suspHeldPose, its velocities zero
    bool suspStop = false;                      //only its velocities zeroed
};

void suspensionVariables(Heli& heli, const Config& config);
void suspensionUpdate(Heli& heli);
void suspensionPlaced(Heli& heli);
std::optional<Vec3> suspensionPlane(const std::vector<Vec3>& points);
double suspensionCastor(Heli& heli, std::size_t index, bool onGround, double velX, double velY, double yawRate, double deltaTime);
WheelResult suspensionWheel(Heli& heli, std::size_t index, double load, double rollShare, double muSide, double muRoll,
    double angle, double velX, double velY, double descent, double deltaTime, double twistHold);

}

#endif
