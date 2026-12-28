#ifndef BMKHS_HELISIM_DLL_RIGID_BODY_H
#define BMKHS_HELISIM_DLL_RIGID_BODY_H

#include "functions/config/config.h"
#include "functions/math/math.h"

namespace bmkhs {

struct Heli;

//Core's rigid body: the airframe's inertia and what Core keeps while it moves and turns the aircraft itself.
//Seeded as rigidBodyVariables seeds it.
struct RigidBody {
    //Inertia tensor about the center of mass, model space, kg m2, and its inverse. Zero without useCoreRigidBody.
    Matrix3 inertiaTensor{};
    Matrix3 inertiaTensorInverse{};

    //Core is moving and turning the aircraft this frame
    bool rigidBodyActive = false;
    //The frame's forces, model space - utilAddForce gathers them: force N, moment about the center of mass N m.
    //The SQF's are impulses; these are plain, and rigidBodyUpdate puts the frame time on.
    Vec3 rigidBodyForce;
    Vec3 rigidBodyMoment;
    //State: model center ASL m, velocity world m/s, attitude world, body rates model space rad/s in Arma's own sense
    Vec3 rigidBodyPos;
    Vec3 rigidBodyVel;
    Vec3 rigidBodyDir{0.0, 1.0, 0.0};
    Vec3 rigidBodyUp{0.0, 0.0, 1.0};
    Vec3 rigidBodyAngVel;
    //When it last touched something, s
    double rigidBodyContactTime = -1.0e9;

    double rigidBodyMovedLogged = -10.0;   //when something else was last found to have moved it, s

    //What rigidBodyUpdate wrote to the aircraft this frame - the SQF's setVelocityTransformation and
    //setAngularVelocity. coreRigidBody hands it out. World space.
    bool rigidBodyWritten = false;
    Vec3 writtenPosASL;                 //the getPosASL point, m
    Vec3 writtenAngularVelocity;        //rad/s, in Arma's own sense
};

void rigidBodyVariables(Heli& heli, const Config& config);
void rigidBodyUpdate(Heli& heli);

}

#endif
