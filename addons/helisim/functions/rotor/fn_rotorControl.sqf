#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli", "_type", "_pitchMin", "_pitchMid", "_pitchMax", "_rollMin", "_rollMid", "_rollMax", "_collMin", "_collMid", "_collMax"];

//The cyclic: the trim is the input's zero, so the same input is the same travel from any trim, a full one a full 1. What the SAS, the
//holds and the mixing add stays as it is. As fn_simpleRotorControl
private _fromTrim = {
	params ["_input", "_trim", "_control"];
	_trim + ((_input max -1.0) min 1.0) + (_control - ([_input, _trim] call bmkhs_fnc_inputFromTrim))
};

private _pitchInput             = _heli getVariable "bmkhs_fltCtrlPitchOut";
private _pitchFeather			= 0.0;

private _rollInput              = _heli getVariable "bmkhs_fltCtrlRollOut";
private _rollFeather			= 0.0;

private _yawInput               = _heli getVariable "bmkhs_fltCtrlYawOut";

private _collInput              = _heli getVariable "bmkhs_fltCtrlCollOut";
private _collFeather            = 0.0;

switch (_type) do {
	case MAIN: {
		_pitchInput    = [_heli getVariable "bmkhs_cyclicFwdAft",    _heli getVariable "bmkhs_forceTrimPosPitch", _pitchInput] call _fromTrim;
		_rollInput     = [_heli getVariable "bmkhs_cyclicLeftRight", _heli getVariable "bmkhs_forceTrimPosRoll",  _rollInput]  call _fromTrim;
		_pitchFeather  = [-1, 1, _pitchInput, _pitchMin, _pitchMid, _pitchMax] call bmkhs_fnc_mathLinearInterpFromCenter;
		//The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
		_rollFeather   = -([-1, 1, -_rollInput, _rollMin, _rollMid, _rollMax] call bmkhs_fnc_mathLinearInterpFromCenter);
		_collFeather   = ([[[0.0, _collMin], [1.0, _collMax]], _collInput] call bmkhs_fnc_mathLinearInterp) select 1;
	};
	case TAIL: {
		_collFeather   = [-1, 1, -_yawInput, _collMin, _collMid, _collMax] call bmkhs_fnc_mathLinearInterpFromCenter;
	};
};

[_pitchFeather, _rollFeather, _collFeather];
