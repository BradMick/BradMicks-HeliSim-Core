#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli", "_rotor"];

//The cyclic: the trim is the input's zero, so the same input is the same travel from any trim, a full one a full 1. What the SAS, the
//holds and the mixing add stays as it is.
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

switch (_rotor get "type") do {
	case MAIN: {
		_pitchInput    = [_heli getVariable "bmkhs_cyclicFwdAft",    _heli getVariable "bmkhs_forceTrimPosPitch", _pitchInput] call _fromTrim;
		_rollInput     = [_heli getVariable "bmkhs_cyclicLeftRight", _heli getVariable "bmkhs_forceTrimPosRoll",  _rollInput]  call _fromTrim;
		//The cyclic fades with the collective on the ground alone, for taxi: in the air it is all there - bmkhs_fnc_rotorVariables
		private _cyclicFade = _heli getVariable "bmkhs_cyclicFade";
		if (_cyclicFade isNotEqualTo [] && {[_heli] call bmkhs_fnc_stateOnGround}) then {
			_cyclicFade params ["_floorScale", "_collAtFloor", "_collAtFull"];
			private _scale = ([[[_collAtFloor, _floorScale], [_collAtFull, 1.0]], _heli getVariable "bmkhs_collectiveOutput"] call bmkhs_fnc_mathLinearInterp) select 1;
			_pitchInput = _pitchInput * _scale;
			_rollInput  = _rollInput  * _scale;
		};
		_pitchFeather  = [-1, 1, _pitchInput, _rotor get "pitchMin", _rotor get "pitchMid", _rotor get "pitchMax"] call bmkhs_fnc_mathLinearInterpFromCenter;
		//The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
		_rollFeather   = -([-1, 1, -_rollInput, _rotor get "rollMin", _rotor get "rollMid", _rotor get "rollMax"] call bmkhs_fnc_mathLinearInterpFromCenter);
		_collFeather   = ([[[0.0, _rotor get "collMin"], [1.0, _rotor get "collMax"]], _collInput] call bmkhs_fnc_mathLinearInterp) select 1;
	};
	case TAIL: {
		_collFeather   = [-1, 1, -_yawInput, _rotor get "collMin", _rotor get "collMid", _rotor get "collMax"] call bmkhs_fnc_mathLinearInterpFromCenter;
	};
};

[_pitchFeather, _rollFeather, _collFeather];
