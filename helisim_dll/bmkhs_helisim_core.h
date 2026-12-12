#ifndef BMKHS_HELISIM_CORE_H
#define BMKHS_HELISIM_CORE_H

//What a pack calls. C linkage, so the names are not mangled.
#ifdef BMKHS_HELISIM_CORE_EXPORTS
#define BMKHS_API extern "C" __declspec(dllexport)
#else
#define BMKHS_API extern "C" __declspec(dllimport)
#endif

//heli is the caller's own number for an aircraft. Each number is a separate helicopter.
BMKHS_API void coreInit(int heli);
BMKHS_API void coreConfig(int heli, const char* config);
BMKHS_API void coreUpdate(int heli, double deltaTime);
BMKHS_API const char* coreConfigErrors(int heli);
//The frame's force at the center of mass and its moment, Core's model axes. deltaTime nullptr: plain, N and N m;
//a frame time: the impulse, N s and N m s, as Arma's addForce and addTorque take.
BMKHS_API void coreForces(int heli, double force[3], double moment[3], const double* deltaTime);
//What Core's rigid body wrote to the aircraft this frame, Core's world axes: its getPosASL point, velocity, forward
//and up, and angular velocity in Arma's own sense. False, nothing filled, on a frame the sim's physics moves it.
BMKHS_API bool coreRigidBody(int heli, double posASL[3], double velocity[3], double vectorDir[3], double vectorUp[3],
    double angularVelocity[3]);
//diagLog's lines since the last call, one to a line
BMKHS_API const char* coreLog(int heli);

#endif
