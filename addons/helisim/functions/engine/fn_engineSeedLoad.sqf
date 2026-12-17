/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineSeedLoad

Description:
    Settles the engines of an aircraft placed running at the torque its trim
    takes, so none has to catch up with the rotor. Each engine's gas generator,
    TGT and torque are the engine model's own for that torque
    (bmkhs_fnc_turboShaftEngineSteadyState), and its governor is already asking
    for the fuel that holds it: the collective's share, then the integral's up
    to its limit, then Np as far under its reference as the rest takes. The
    power turbines and the drivetrain start at that Np.

Parameters:
    _heli    - The helicopter [Object]
    _torque  - The running engines' share of their 100% torque [Number]
    _rotorTq - Each rotor's demand at the engine shaft, Nm [Array]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_torque", "_rotorTq"];

//The transmission's filtered demand, already settled
_heli setVariable ["bmkhs_reqEngTorque", +_rotorTq];

//The collective as the governor reads it
private _coll = (((_heli getVariable "bmkhs_collectiveOutput") + (_heli getVariable ["bmkhs_fmcAltHoldCollOut", 0.0])) max 0.0) min 1.0;

private _engines = _heli getVariable "bmkhs_engines";
private _failed  = _heli getVariable "bmkhs_engFailed";
private _nps     = [];
{
    if !(_failed select _forEachIndex) then {
        private _fnc = missionNamespace getVariable format ["bmkhs_fnc_%1SteadyState", _x get "engineType"];
        ([_heli, _x, _torque] call _fnc) params ["_ng", "_tgt", "_fuel", "_share"];

        [_heli, "bmkhs_engPctNg",    _forEachIndex, _ng] call bmkhs_fnc_utilSetArrayVariable;
        //Ng is steady, so the Ng limiter sees no rate to anticipate
        [_heli, "bmkhs_engNgPrev",   _forEachIndex, _ng] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engNgRate",   _forEachIndex, 0.0] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engTgt",      _forEachIndex, _tgt] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engOutputTq", _forEachIndex, _share * (_x get "refTq")] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPctTq",    _forEachIndex, _share] call bmkhs_fnc_utilSetArrayVariable;

        //The governor worked backwards from its fuel
        private _pid   = (_heli getVariable "bmkhs_pid_engine") select _forEachIndex;
        private _kp    = _pid get "kp";
        private _ki    = _pid get "ki";
        private _clamp = _pid get "ki_clamp";
        private _left  = _fuel - (_coll * (_x get "ffwdGain"));
        private _integral = if (_ki > 0.0) then { ((_left / _ki) max -_clamp) min _clamp } else { 0.0 };
        private _error    = if (_kp > 0.0) then { (_left - (_ki * _integral)) / _kp } else { 0.0 };
        _pid set ["integral",  _integral];
        _pid set ["prevError", _error];
        //It has had control all along, its reference at trim
        [_heli, "bmkhs_engNpRef", _forEachIndex, 1.0] call bmkhs_fnc_utilSetArrayVariable;
        _nps pushBack (1.0 - _error);
    };
} forEach _engines;
if (_nps isEqualTo []) exitWith {};

//One shaft: every engine at the lowest of their speeds, so every freewheel grips
private _np = selectMin _nps;
{
    if !(_failed select _forEachIndex) then {
        [_heli, "bmkhs_engNp",    _forEachIndex, _np] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPctNp", _forEachIndex, _np * (_x get "npFly")] call bmkhs_fnc_utilSetArrayVariable;
    };
} forEach _engines;
private _outputRpm = _np * ((_engines select 0) get "npFly") * (_heli getVariable "bmkhs_engDesignRpm");
_heli setVariable ["bmkhs_xmsnOutputRpm", _outputRpm];
_heli setVariable ["bmkhs_rtrRpm",        _outputRpm / (_heli getVariable "bmkhs_engDesignRpm")];
