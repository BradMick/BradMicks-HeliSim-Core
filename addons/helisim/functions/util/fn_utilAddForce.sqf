//Force at the center of mass, its moment as a torque unless _applyTorque is false - impulse and point in model space
params ["_heli", "_impulse", "_point", ["_applyTorque", true]];

private _com = getCenterOfMass _heli;

//A trim solve's run - its forces are tallied, not applied (bmkhs_fnc_trimForces)
if (_heli getVariable "bmkhs_trimSolving") exitWith {
    _heli setVariable ["bmkhs_trimSolveForce", (_heli getVariable "bmkhs_trimSolveForce") vectorAdd _impulse];
    if (_applyTorque) then {
        _heli setVariable ["bmkhs_trimSolveMoment",
            (_heli getVariable "bmkhs_trimSolveMoment") vectorAdd ((_point vectorDiff _com) vectorCrossProduct _impulse)];
    };
};

//Core's rigid body moves and turns the aircraft itself from the frame's forces - bmkhs_fnc_rigidBodyUpdate
if (_heli getVariable "bmkhs_rigidBodyActive") exitWith {
    _heli setVariable ["bmkhs_rigidBodyForceImpulse", (_heli getVariable "bmkhs_rigidBodyForceImpulse") vectorAdd _impulse];
    if (_applyTorque) then {
        _heli setVariable ["bmkhs_rigidBodyMomentImpulse",
            (_heli getVariable "bmkhs_rigidBodyMomentImpulse") vectorAdd ((_point vectorDiff _com) vectorCrossProduct _impulse)];
    };
};

_heli addForce [_heli vectorModelToWorld _impulse, _com];
if (_applyTorque) then {
    //addTorque is world space and left-handed
    _heli addTorque (_heli vectorModelToWorld (((_point vectorDiff _com) vectorCrossProduct _impulse) vectorMultiply -1));
};
