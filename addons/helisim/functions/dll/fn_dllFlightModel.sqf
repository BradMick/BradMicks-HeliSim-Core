/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllFlightModel

Description:
    Core's DLL flies the rotors, the fuselage and the wings, in
    fn_coreUpdateFlightModel's place, and everything else stays on the SQF. For an
    aircraft whose systems, FMC or wheels the DLL has not (bmkhs_fnc_dllSwitch).
    Its force goes where fn_utilAddForce's would: to a trim solve's tally, to
    Core's rigid body, or to Arma.

Parameters:
    _heli - The helicopter [Object]

Returns:
    It flew. If not, the aircraft is on the SQF from this frame [Boolean]
---------------------------------------------------------------------------- */
params ["_heli"];

if (!local _heli) exitWith { false };

private _t0      = diag_tickTime;
private _lost    = _heli getVariable "bmkhs_partsLost";
private _torque  = _heli getVariable "bmkhs_reqEngTorque";
private _azimuth = _heli getVariable "bmkhs_rtrAzimuth";
private _blades  = _heli getVariable "bmkhs_bladeState";
private _solving = _heli getVariable "bmkhs_trimSolving";
private _com     = getCenterOfMass _heli;
//In armaFlightModel's order
private _args = [_heli getVariable "bmkhs_dllId", [
    _heli getVariable "bmkhs_deltaTime", _solving,
    _heli getVariable "bmkhs_velModelSpace", _heli getVariable "bmkhs_angVelModelSpace", _heli getVariable "bmkhs_vel2D",
    _heli getVariable "bmkhs_rho", _heli getVariable "bmkhs_barAlt", _com, _heli getVariable "bmkhs_gwt",
    vectorDir _heli, vectorUp _heli,
    ((getPosWorld _heli) select 2) - ((getPosASL _heli) select 2), _heli getVariable "bmkhs_radAlt",
    _heli getVariable "bmkhs_fltCtrlPitchOut", _heli getVariable "bmkhs_fltCtrlRollOut",
    _heli getVariable "bmkhs_fltCtrlYawOut", _heli getVariable "bmkhs_fltCtrlCollOut",
    _heli getVariable "bmkhs_collectiveOutput", _heli getVariable "bmkhs_xmsnOutputRpm",
    _heli getVariable ["bmkhs_dcBusOn", true], _heli getVariable "bmkhs_stabilatorPosition",
    [_heli, "stabilator"] call bmkhs_fnc_damageGet,
    "verticalFin" in _lost, "stabilator" in _lost, "tailboom" in _lost,
    (_heli getVariable "bmkhs_simpleRotors") apply { [_heli, _x get "damageRole"] call bmkhs_fnc_damageGet } apply { [_x] }
]];
//Each rotor's damage, then its torque, azimuth and blades
private _rotors = (_args select 1) deleteAt 25;
{ _x append [_torque select _forEachIndex, _azimuth select _forEachIndex, _blades select _forEachIndex] } forEach _rotors;
(_args select 1) pushBack _rotors;

private _t1   = diag_tickTime;
private _call = "bmkhs_helisim_core" callExtension ["flightModel", _args];
private _t2   = diag_tickTime;
if ((_call select 1) != 0 || {(_call select 2) != 0}) exitWith {
    _heli setVariable ["bmkhs_flightModelDll", false];
    private _msg = format ["Core: SQF. The DLL stopped: %1 (%2)", _call select 0, _call select 2];
    diag_log text ("[BMKHS] " + _msg);
    systemChat ("HeliSim " + _msg);
    false
};

(parseSimpleArray (_call select 0)) params ["_force", "_moment", "_stabilator", "_thrust", "_azimuths", "_imbalance", "_torques", "_instant", "_moi"];
_heli setVariable ["bmkhs_rtrThrust",           _thrust];
_heli setVariable ["bmkhs_rtrAzimuth",          _azimuths];
_heli setVariable ["bmkhs_rtrImbalance",        _imbalance];
_heli setVariable ["bmkhs_reqEngTorque",        _torques];
_heli setVariable ["bmkhs_reqEngTorqueInstant", _instant];
_heli setVariable ["bmkhs_rtrMoi",              _moi];
if (_heli getVariable "bmkhs_dllHasStabilator") then {
    _heli setVariable ["bmkhs_stabilatorPosition", _stabilator];
    _heli animate ["Hstab", _stabilator];
};

switch (true) do {
    case _solving: {
        _heli setVariable ["bmkhs_trimSolveForce",  (_heli getVariable "bmkhs_trimSolveForce")  vectorAdd _force];
        _heli setVariable ["bmkhs_trimSolveMoment", (_heli getVariable "bmkhs_trimSolveMoment") vectorAdd _moment];
    };
    case (_heli getVariable "bmkhs_rigidBodyActive"): {
        _heli setVariable ["bmkhs_rigidBodyForceImpulse",  (_heli getVariable "bmkhs_rigidBodyForceImpulse")  vectorAdd _force];
        _heli setVariable ["bmkhs_rigidBodyMomentImpulse", (_heli getVariable "bmkhs_rigidBodyMomentImpulse") vectorAdd _moment];
    };
    default {
        _heli addForce [_heli vectorModelToWorld _force, _com];
        //addTorque is world space and left-handed
        _heli addTorque (_heli vectorModelToWorld (_moment vectorMultiply -1));
    };
};
private _cost = _heli getVariable "bmkhs_dllCost";
_cost set [0, (_cost select 0) + (_t1 - _t0)];
_cost set [1, (_cost select 1) + (_t2 - _t1)];
_cost set [2, (_cost select 2) + (diag_tickTime - _t2)];

[_heli] call bmkhs_fnc_rotorEffects;
true
