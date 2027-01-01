/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rigidBodyVariables

Description:
    Declares Core's rigid body: the airframe's inertia tensor and the state Core
    keeps while it moves and turns the aircraft itself (bmkhs_fnc_rigidBodyUpdate).

Parameters:
    _heli   - The helicopter [Object]
    _config - The aircraft's BMKHS_HeliSim config [Config]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_config"];

//Inertia tensor about the center of mass, model space (x right, y forward, z up), kg m2: inertia[] its diagonal
//{pitch, roll, yaw}, inertiaProducts[] its off-diagonal terms {xy, xz, yz}. Arma turns the aircraft on its geometry LOD's.
private _inertia  = getArray (_config >> "inertia");
private _products = getArray (_config >> "inertiaProducts");
private _tensor   = [];
private _inverse  = [];
if (_heli getVariable "bmkhs_useCoreRigidBody") then {
    if ((count _inertia) != 3 || {(count _products) != 3} || {(_inertia findIf {_x <= 0.0}) >= 0}) then {
        "[BMKHS] RIGID BODY CONFIG ERROR: useCoreRigidBody = 1 needs inertia[] = {pitch, roll, yaw} and inertiaProducts[] = {xy, xz, yz} in kg m2. Arma's physics moves this aircraft."
            call bmkhs_fnc_utilConfigError;
        _heli setVariable ["bmkhs_useCoreRigidBody", false];
    } else {
        _inertia  params ["_xx", "_yy", "_zz"];
        _products params ["_xy", "_xz", "_yz"];
        _tensor = [[_xx, _xy, _xz], [_xy, _yy, _yz], [_xz, _yz, _zz]];
        private _det = (_xx * ((_yy * _zz) - (_yz * _yz))) - (_xy * ((_xy * _zz) - (_yz * _xz))) + (_xz * ((_xy * _yz) - (_yy * _xz)));
        _inverse = [
            [(_yy * _zz) - (_yz * _yz), (_xz * _yz) - (_xy * _zz), (_xy * _yz) - (_xz * _yy)],
            [(_xz * _yz) - (_xy * _zz), (_xx * _zz) - (_xz * _xz), (_xy * _xz) - (_xx * _yz)],
            [(_xy * _yz) - (_xz * _yy), (_xy * _xz) - (_xx * _yz), (_xx * _yy) - (_xy * _xy)]
        ] apply { _x vectorMultiply (1.0 / _det) };
    };
};
_heli setVariable ["bmkhs_inertiaTensor",          _tensor];
_heli setVariable ["bmkhs_inertiaTensorInverse",   _inverse];

//Core is moving and turning the aircraft this frame - off while held on its wheels, on the ground without
//wheels and after a contact, where Arma keeps it
_heli setVariable ["bmkhs_rigidBodyActive",        false];
//The frame's impulses, model space - bmkhs_fnc_utilAddForce gathers them: force N s, moment about the center of mass N m s
_heli setVariable ["bmkhs_rigidBodyForceImpulse",  [0.0, 0.0, 0.0]];
_heli setVariable ["bmkhs_rigidBodyMomentImpulse", [0.0, 0.0, 0.0]];
//State: model center ASL m, velocity world m/s, attitude world, body rates model space rad/s in Arma's own sense
_heli setVariable ["bmkhs_rigidBodyPos",           [0.0, 0.0, 0.0]];
//Zeus moved it since the last frame, and when that was last logged (bmkhs_fnc_rigidBodyMoved)
_heli setVariable ["bmkhs_rigidBodyMoved",         false];
_heli setVariable ["bmkhs_rigidBodyMovedLogged",   -10.0];
_heli setVariable ["bmkhs_rigidBodyVel",           [0.0, 0.0, 0.0]];
_heli setVariable ["bmkhs_rigidBodyDir",           [0.0, 1.0, 0.0]];
_heli setVariable ["bmkhs_rigidBodyUp",            [0.0, 0.0, 1.0]];
_heli setVariable ["bmkhs_rigidBodyAngVel",        [0.0, 0.0, 0.0]];
//Arma's getPosASL point from the model center, model space m
_heli setVariable ["bmkhs_rigidBodyOffset",        [0.0, 0.0, 0.0]];
//When it last touched something - Arma's physics has the aircraft for RIGID_BODY_CONTACT_TIME after,
//but for the ground under its own wheels (bmkhs_fnc_rigidBodyContact)
_heli setVariable ["bmkhs_rigidBodyContactTime",   -1.0e9];
if (isNil {_heli getVariable "bmkhs_rigidBodyContactEH"}) then {
    _heli setVariable ["bmkhs_rigidBodyContactEH", _heli addEventHandler ["EpeContactStart", {
        params ["_heli", "_other", "", "", "", "", "_pos"];
        [_heli, _other, _pos] call bmkhs_fnc_rigidBodyContact;
    }]];
};
