#ifndef BMKHS_HELISIM_DLL_STATE_H
#define BMKHS_HELISIM_DLL_STATE_H

#include "functions/math/math.h"

namespace bmkhs {

struct Heli;

//The aircraft's own state: velocities, accelerations and what is worked out from them. stateVariables seeds it.
struct State {
    double deltaTime = 0.0;             //frame time, s - or the step's, of a long frame
    int frameSteps = 1;                 //the steps coreUpdate works the frame in

    double gndSpeed = 0.0;              //m/s
    double vel2D = 0.0;                 //m/s - what a pitot reads
    double vel3D = 0.0;                 //m/s - what an air data sensor reads
    Vec3 velWindModelSpace;
    Vec3 velModelSpace;                 //through the air - what the flight model uses
    Vec3 velModelSpaceNoWind;           //over the ground
    Vec3 velWorldSpace;
    Vec3 velWorldSpaceNoWind;
    Vec3 velWorldSpaceNoWind_prev;
    double velClimb = 0.0;              //m/s
    //Smoothed copies of the velocities - display only
    Vec3 velModelSpaceNoWindFiltered;
    Vec3 velWorldSpaceNoWindFiltered;
    Vec3 velWorldSpaceFiltered;
    Vec3 angVelModelSpace;              //rad/s
    Vec3 angAccModelSpace;              //rad/s2 - the rate's change over the frame

    Vec3 worldAccel;
    Vec3 bodyAccel{0.0, 0.0, 9.806};    //specific force, body axes, smoothed, m/s2: 1 g up at rest
    Vec3 loadFactor;                    //g at the centre of mass
    double rtrRpm = 0.0;

    double velX_prev = 0.0;
    double accelX = 0.0;
    double velY_prev = 0.0;
    double accelY = 0.0;
    double velZ_prev = 0.0;
    double accelZ = 0.0;

    double aero_beta_deg = 0.0;         //sideslip, deg
    double aero_beta_g = 0.0;           //lateral g - the trim ball
    double aero_beta_g_prev = 0.0;

    double radAlt = 0.0;                //height above the ground, m
};

void stateVariables(Heli& heli);
void stateDeltaTime(Heli& heli, double deltaTime);
void stateVelocities(Heli& heli);
void stateAccelerations(Heli& heli);
void stateAltitude(Heli& heli);
bool stateOnGround(const Heli& heli);
void stateAeroValues(Heli& heli);
double stateRtrRpm(Heli& heli);

}

#endif
