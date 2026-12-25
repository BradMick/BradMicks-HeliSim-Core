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
//The pilot's binds as they move, by Core's CfgUserActions names, once Core is initialised: an analog one's value, 0..1, each way
//its own bind (bmkhs_hotasPedalLeft); a key's, pressed or released (bmkhs_kbGamepadPedalLeft). Core decides which has the axis.
BMKHS_API void inputAnalogHandler(int heli, const char* name, double value);
BMKHS_API void inputNonAnalogHandler(int heli, const char* name, bool value);
//A flight control action pressed or released, by Core's action name: bmkhs_forceTrim, bmkhs_forceTrimPanic,
//bmkhs_stickyInterrupt
BMKHS_API void inputControlHandle(int heli, const char* name, bool state);
BMKHS_API const char* coreConfigErrors(int heli);
//The frame's force at the center of mass and its moment, Core's model axes. impulse false: plain, N and N m;
//true: times the frame time Core flew the frame with, N s and N m s, as Arma's addForce and addTorque take.
BMKHS_API void coreForces(int heli, double force[3], double moment[3], bool impulse);
//What Core's rigid body wrote to the aircraft this frame, Core's world axes: its getPosASL point, velocity, forward
//and up, and angular velocity in Arma's own sense. False, nothing filled, on a frame the sim's physics moves it.
BMKHS_API bool coreRigidBody(int heli, double posASL[3], double velocity[3], double vectorDir[3], double vectorUp[3],
    double angularVelocity[3]);
//The aircraft's running state as one bit-packed packet, for the machine that owns it to send the others: its length in
//bytes, 0 where it does not fit. And the others' taking of it: false, nothing changed, for one that is not this aircraft's.
BMKHS_API int coreNetSend(int heli, unsigned char* buffer, int capacity);
BMKHS_API bool coreNetReceive(int heli, const unsigned char* packet, int length);
//diagLog's lines since the last call, one to a line
BMKHS_API const char* coreLog(int heli);
//A rotor's speed this frame, rpm, in the order the pack declares them. 0 for a rotor not declared.
BMKHS_API double coreRotorRpm(int heli, int rotor);
//A value Core publishes, by its published name (bmkhs_..., AIRCRAFT_GUIDE), in its units and senses; an array's
//element by index, 0 otherwise. 0 for a name Core does not publish here - logged once - or an index out of range.
BMKHS_API double coreGetNumber(int heli, const char* name, int index);
//What the control indicator shows: pitch + forward, roll + left, pedal + right, each -1..1; collective 0..1.
//The trim, and the trim with what the SAS and the holds add.
struct CoreCtrlVis {
    double pitch, roll, pedal, collective;
    double trimPitch, trimRoll, trimPedal;
    double sasPitch, sasRoll, sasPedal;
};
BMKHS_API void coreCtrlVis(int heli, CoreCtrlVis* values);
//One of Core's settings, by its name in Arma (bmkhs_..., fn_eventPreInit): 1 on, 0 off. A name Core does not set
//here is logged once.
BMKHS_API void coreSetSetting(int heli, const char* name, double value);

//The DCS entry. A pack's EFM hands each EFM API call to the export of the same name, ed_fm_<name> to dcs<Name>,
//and the pack's main declarations file at a start. DCS flies Core's aircraft 0.
BMKHS_API void dcsColdStart(const char* config);
BMKHS_API void dcsHotStart(const char* config);
BMKHS_API void dcsHotStartInAir(const char* config);
BMKHS_API void dcsSetSurface(double h, double hObj, unsigned surfaceType, double normalX, double normalY, double normalZ);
BMKHS_API void dcsSetAtmosphere(double h, double t, double a, double ro, double p, double windX, double windY, double windZ);
BMKHS_API void dcsSetCurrentMassState(double mass, double centerOfMassX, double centerOfMassY, double centerOfMassZ,
    double momentOfInertiaX, double momentOfInertiaY, double momentOfInertiaZ);
//Fuel, kg. DCS's mass is without it: dcsChangeMass gives what it adds and burns off, until it returns false.
BMKHS_API void dcsSetInternalFuel(double fuel);
BMKHS_API double dcsGetInternalFuel();
BMKHS_API void dcsSetExternalFuel(int station, double fuel, double x, double y, double z);
BMKHS_API double dcsGetExternalFuel();
BMKHS_API void dcsUnlimitedFuel(bool unlimited);
//The rounds left in the gun on a station, DCS's number for it, 0 up
BMKHS_API void dcsSetRounds(int station, double rounds);
//Whether a part of class DcsEquipment, 0 up, is on the aircraft
BMKHS_API void dcsSetEquipment(int index, bool fitted);
BMKHS_API bool dcsChangeMass(double& mass, double pos[3], double inertia[3]);
BMKHS_API void dcsRelease();
BMKHS_API void dcsSetCurrentState(double ax, double ay, double az, double vx, double vy, double vz, double px, double py,
    double pz, double omegadotx, double omegadoty, double omegadotz, double omegax, double omegay, double omegaz,
    double quaternionX, double quaternionY, double quaternionZ, double quaternionW);
BMKHS_API void dcsSetCurrentStateBodyAxis(double ax, double ay, double az, double vx, double vy, double vz,
    double windVx, double windVy, double windVz, double omegadotx, double omegadoty, double omegadotz,
    double omegax, double omegay, double omegaz, double yaw, double pitch, double roll,
    double angleOfAttack, double angleOfSlide);
//The command numbers are DcsCommand's (functions/dcs/dcs.h)
BMKHS_API void dcsSetCommand(int command, float value);
//ed_fm_suspension_info's acting_force
BMKHS_API void dcsSuspensionFeedback(int idx, const double actingForce[3]);
BMKHS_API void dcsSimulate(double dt);
BMKHS_API void dcsAddLocalForce(double force[3], double pos[3]);
BMKHS_API void dcsAddLocalMoment(double moment[3]);
BMKHS_API double dcsGetParam(unsigned param);
//Core's lines for the HeliSim debug window, the first its title
BMKHS_API unsigned long long dcsDebugWatch(int level, char* buffer, unsigned long long size);

#endif
