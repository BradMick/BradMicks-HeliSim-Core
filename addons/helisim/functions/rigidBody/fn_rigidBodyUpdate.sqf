/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rigidBodyUpdate

Description:
    Core's rigid body - the six degrees of freedom of the airframe, integrated
    by Core (Padfield, Helicopter Flight Dynamics, Eqs. 3.1-3.6 and 3A.42).

    In flight, with useCoreRigidBody, every force of the frame is gathered by
    bmkhs_fnc_utilAddForce instead of being handed to Arma. Here:
      velocity  - the force equations: the forces over the mass, plus gravity
      rates     - the moment equations: the moments through the whole inertia
                  tensor, with the gyroscopic coupling between the axes
      attitude  - turned by the rates
      position  - moved on by the velocity; the model center, which the gear
                  animation does not move
    and the four are written to the aircraft. Nothing but Core's own forces
    moves or turns it: Arma's helicopter classes set an aircraft's rates toward
    its velocity vector on every step, and an angular velocity write alone does
    not hold against that.

    On Core's wheels it has the aircraft on the ground too: the struts and
    grip are forces of the frame like any other. Arma's physics has it while
    it is held on its wheels, on the ground without wheels, and for
    RIGID_BODY_CONTACT_TIME after touching anything but the ground under its
    own wheels: collisions are Arma's.

    Limits keep it sane: each body rate inside RIGID_BODY_RATE_MAX_PITCH /
    _ROLL / _YAW, the speed inside RIGID_BODY_SPEED_MAX, and a frame whose
    result is not a number is thrown away and the aircraft handed to Arma.

    Moved or turned by something else - Zeus, a script - further than its own
    travel accounts for, it goes on from where it was put: at the speed it had, or
    stopped if that was under RIGID_BODY_MOVED_SPEED.

    Called once a frame, after every force of the frame.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli"];

//Arma's while held on its wheels, on the ground without wheels, and for RIGID_BODY_CONTACT_TIME after a contact
//(bmkhs_fnc_rigidBodyContact)
private _active = (_heli getVariable "bmkhs_useCoreRigidBody")
                  && {(_heli getVariable "bmkhs_suspHeldPose") isEqualTo []}
                  && {(_heli getVariable "bmkhs_numWheels") > 0 || {!([_heli] call bmkhs_fnc_stateOnGround)}}
                  && {(CBA_missionTime - (_heli getVariable "bmkhs_rigidBodyContactTime")) > RIGID_BODY_CONTACT_TIME};
if (!_active) exitWith {
    _heli setVariable ["bmkhs_rigidBodyActive", false];
};

//Taken over this frame, from the aircraft as Arma has it - this frame's forces went to Arma
if !(_heli getVariable "bmkhs_rigidBodyActive") exitWith {
    _heli setVariable ["bmkhs_rigidBodyActive",        true];
    _heli setVariable ["bmkhs_rigidBodyForceImpulse",  [0.0, 0.0, 0.0]];
    _heli setVariable ["bmkhs_rigidBodyMomentImpulse", [0.0, 0.0, 0.0]];
    _heli setVariable ["bmkhs_rigidBodyPos",           getPosWorld _heli];
    _heli setVariable ["bmkhs_rigidBodyVel",           velocity _heli];
    _heli setVariable ["bmkhs_rigidBodyDir",           vectorDir _heli];
    _heli setVariable ["bmkhs_rigidBodyUp",            vectorUp _heli];
    _heli setVariable ["bmkhs_rigidBodyAngVel",        angularVelocityModelSpace _heli];
};

private _deltaTime     = _heli getVariable "bmkhs_deltaTime";

//Put somewhere else since Core's last frame. On a frame's first step: in the later ones Arma gives the old position
if ((_heli getVariable "bmkhs_stepStart") == 0.0) then {
    private _frame  = _deltaTime * (_heli getVariable ["bmkhs_frameSteps", 1]);
    private _away   = (getPosWorld _heli) vectorDistance (_heli getVariable "bmkhs_rigidBodyPos");
    private _turned = acos ((((vectorDir _heli) vectorDotProduct (_heli getVariable "bmkhs_rigidBodyDir")) max -1.0) min 1.0);
    private _speed  = vectorMagnitude (_heli getVariable "bmkhs_rigidBodyVel");
    private _spin   = deg (vectorMagnitude (_heli getVariable "bmkhs_rigidBodyAngVel"));
    if (_away > RIGID_BODY_MOVED_DIST + 2.0 * _speed * _frame || {_turned > RIGID_BODY_MOVED_DEG + 2.0 * _spin * _frame}) then {
        if (CBA_missionTime - (_heli getVariable "bmkhs_rigidBodyMovedLogged") >= 1.0) then {
            diag_log text format ["[BMKHS] MOVED: something else put the aircraft %1 m and %2 deg from where Core had it, at %3 m/s", _away toFixed 1, _turned toFixed 0, _speed toFixed 1];
        };
        _heli setVariable ["bmkhs_rigidBodyMovedLogged", CBA_missionTime];
        _heli setVariable ["bmkhs_rigidBodyPos", getPosWorld _heli];
        _heli setVariable ["bmkhs_rigidBodyDir", vectorDir _heli];
        _heli setVariable ["bmkhs_rigidBodyUp",  vectorUp _heli];
        if (_speed < RIGID_BODY_MOVED_SPEED) then {
            _heli setVariable ["bmkhs_rigidBodyVel",    [0.0, 0.0, 0.0]];
            _heli setVariable ["bmkhs_rigidBodyAngVel", [0.0, 0.0, 0.0]];
        };
    };
};
private _forceImpulse  = _heli getVariable "bmkhs_rigidBodyForceImpulse";
private _momentImpulse = _heli getVariable "bmkhs_rigidBodyMomentImpulse";
_heli setVariable ["bmkhs_rigidBodyForceImpulse",  [0.0, 0.0, 0.0]];
_heli setVariable ["bmkhs_rigidBodyMomentImpulse", [0.0, 0.0, 0.0]];

private _dir   = _heli getVariable "bmkhs_rigidBodyDir";
private _up    = _heli getVariable "bmkhs_rigidBodyUp";
private _right = _dir vectorCrossProduct _up;

//Force equations (3.1-3.3), in earth axes: the forces over the mass, and gravity
private _forceWorld = ((_right vectorMultiply (_forceImpulse select 0)) vectorAdd (_dir vectorMultiply (_forceImpulse select 1)))
                      vectorAdd (_up vectorMultiply (_forceImpulse select 2));
private _vel = ((_heli getVariable "bmkhs_rigidBodyVel") vectorAdd (_forceWorld vectorMultiply (1.0 / (getMass _heli))))
               vectorAdd [0.0, 0.0, -GRAVITY * _deltaTime];
//Limit: past RIGID_BODY_SPEED_MAX the velocity is scaled back to it, its direction kept
private _speed = vectorMagnitude _vel;
if (_speed > RIGID_BODY_SPEED_MAX) then { _vel = _vel vectorMultiply (RIGID_BODY_SPEED_MAX / _speed) };

//Moment equations (3.4-3.6), model space, right-handed: tensor x rate change = moment - rate x (tensor x rate).
//Arma's rates are left-handed, so they are turned about going in and coming out.
private _tensor  = _heli getVariable "bmkhs_inertiaTensor";
private _inverse = _heli getVariable "bmkhs_inertiaTensorInverse";
private _rate    = (_heli getVariable "bmkhs_rigidBodyAngVel") vectorMultiply -1.0;
private _angMom  = _tensor apply { _x vectorDotProduct _rate };
private _turning = _momentImpulse vectorDiff ((_rate vectorCrossProduct _angMom) vectorMultiply _deltaTime);
_rate            = _rate vectorAdd (_inverse apply { _x vectorDotProduct _turning });
//Limits: each rate is held inside its maximum - {pitch, roll, yaw}
_rate = [
    ((_rate select 0) max -(rad RIGID_BODY_RATE_MAX_PITCH)) min (rad RIGID_BODY_RATE_MAX_PITCH),
    ((_rate select 1) max -(rad RIGID_BODY_RATE_MAX_ROLL))  min (rad RIGID_BODY_RATE_MAX_ROLL),
    ((_rate select 2) max -(rad RIGID_BODY_RATE_MAX_YAW))   min (rad RIGID_BODY_RATE_MAX_YAW)
];
private _angVel  = _rate vectorMultiply -1.0;

//Attitude (3A.42, as a turn of the body axes): turned by the rates over the frame, world space
private _rateWorld = ((_right vectorMultiply (_rate select 0)) vectorAdd (_dir vectorMultiply (_rate select 1)))
                     vectorAdd (_up vectorMultiply (_rate select 2));
private _turn      = _rateWorld vectorMultiply _deltaTime;
_dir               = vectorNormalized (_dir vectorAdd (_turn vectorCrossProduct _dir));
_up                = _up vectorAdd (_turn vectorCrossProduct _up);
_up                = vectorNormalized (_up vectorDiff (_dir vectorMultiply (_up vectorDotProduct _dir)));

//Position: moved on by the velocity
private _pos = (_heli getVariable "bmkhs_rigidBodyPos") vectorAdd (_vel vectorMultiply _deltaTime);

//Not a number anywhere: the frame is thrown away and Arma has the aircraft, as after a contact
if ([(_vel vectorDotProduct _vel) + (_rate vectorDotProduct _rate) + (_dir vectorDotProduct _dir)
     + (_up vectorDotProduct _up) + (_pos vectorDotProduct _pos)] call bmkhs_fnc_mathIsInf) exitWith {
    _heli setVariable ["bmkhs_rigidBodyActive",      false];
    _heli setVariable ["bmkhs_rigidBodyContactTime", CBA_missionTime];
    diag_log text "[BMKHS] RIGID BODY: a value was not a number - frame discarded, the aircraft handed to Arma";
};

_heli setVariable ["bmkhs_rigidBodyPos",    _pos];
_heli setVariable ["bmkhs_rigidBodyVel",    _vel];
_heli setVariable ["bmkhs_rigidBodyDir",    _dir];
_heli setVariable ["bmkhs_rigidBodyUp",     _up];
_heli setVariable ["bmkhs_rigidBodyAngVel", _angVel];

//Arma places the aircraft by its getPosASL point, which rides on the gear animation: Core's model center is
//written as that point, its offset carried in model space and turned with the new attitude
//Read on a frame's first step: in the later ones Arma gives the new attitude with the old position
if ((_heli getVariable "bmkhs_stepStart") == 0.0) then {
    _heli setVariable ["bmkhs_rigidBodyOffset", _heli vectorWorldToModel ((getPosASL _heli) vectorDiff (getPosWorld _heli))];
};
private _offset = _heli getVariable "bmkhs_rigidBodyOffset";
private _posASL = _pos vectorAdd (((((_dir vectorCrossProduct _up) vectorMultiply (_offset select 0))
                  vectorAdd (_dir vectorMultiply (_offset select 1))) vectorAdd (_up vectorMultiply (_offset select 2))));

//Written to the aircraft: position, velocity and attitude in one write. Apart, the attitude write stopped the
//aircraft until the velocity write restarted it - a stop and a start every frame on every other machine.
_heli setVelocityTransformation [_posASL, _posASL, _vel, _vel, _dir, _dir, _up, _up, 1.0];
_heli setAngularVelocity (_rateWorld vectorMultiply -1.0);
