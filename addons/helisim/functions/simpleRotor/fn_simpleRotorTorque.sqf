/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_simpleRotorTorque

Description:
    Refers a rotor's torque to the engine shaft and publishes what the
    transmission and the torque gauge read.

    The rotor's drag torque IS what the drivetrain feels - the drag table
    carries induced and profile together, and its airspeed columns carry how
    they vary with speed. Nothing is derived here; the torque arrives already
    computed.

Parameters:
    _heli        - The helicopter [Unit].
    _rotorIndex  - Which rotor [Number].
    _rotorTorque - Torque at the rotor shaft (Nm) [Number].
    _gearRatio   - Rotor to engine shaft [Number].
    _numBlades   - Blade count [Number].
    _bladeMass   - Mass of one blade (kg) [Number].
    _bladeRadius - Blade radius (m) [Number].
    _torqueTau   - Torque filter time constant (s) [Number].
    _deltaTime   - Frame time (s) [Number].
    _destroyed   - The rotor has come apart, so there is nothing left to spin [Bool].

Returns:
    Nothing. Publishes bmkhs_reqEngTorque, bmkhs_reqEngTorqueInstant and bmkhs_rtrMoi.

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_rotorIndex", "_rotorTorque", "_gearRatio", "_numBlades", "_bladeMass", "_bladeRadius", "_torqueTau", "_deltaTime", "_destroyed"];

if (!local _heli) exitWith {};

//A destroyed rotor produces nothing
if (_destroyed) then {
    _numBlades = 0;
    _bladeMass = 0.0;
};

//The transmission divides by it, so zero means Nr never moves.
private _rtrMoi = _numBlades * ((1.0 / 3.0) * _bladeMass * (_bladeRadius * _bladeRadius));
[_heli, "bmkhs_rtrMoi", _rotorIndex, _rtrMoi, true] call bmkhs_fnc_utilSetArrayVariable;

private _reqEngTorque = if (_gearRatio > 0.0) then { _rotorTorque / _gearRatio } else { 0.0 };
//Unfiltered - the trim solve's torque (bmkhs_fnc_trimForces)
[_heli, "bmkhs_reqEngTorqueInstant", _rotorIndex, _reqEngTorque] call bmkhs_fnc_utilSetArrayVariable;

//1 - exp(-dt/tau), so the filter is the same at 30 fps and 144.
private _tqSmoothed = (_heli getVariable "bmkhs_reqEngTorque") select _rotorIndex;
private _tqAlpha    = 1.0 - (exp (-_deltaTime / _torqueTau));
_tqSmoothed         = _tqSmoothed + ((_reqEngTorque - _tqSmoothed) * _tqAlpha);
if ([_tqSmoothed] call bmkhs_fnc_mathIsNan || [_tqSmoothed] call bmkhs_fnc_mathIsInf) then { _tqSmoothed = 0.0; };

//Local - it changes every frame, and only this machine's transmission reads it. It travels in
//the packed state (fn_coreNetSend) for whoever takes the aircraft next.
[_heli, "bmkhs_reqEngTorque", _rotorIndex, _tqSmoothed] call bmkhs_fnc_utilSetArrayVariable;
