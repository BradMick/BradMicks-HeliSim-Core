#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli", "_rotor"];

private _pitchInput             = _heli getVariable "bmkhs_fltCtrlPitchOut";
private _pitchFeather			= 0.0;

private _rollInput              = _heli getVariable "bmkhs_fltCtrlRollOut";
private _rollFeather			= 0.0;

private _yawInput               = _heli getVariable "bmkhs_fltCtrlYawOut";

private _collInput              = _heli getVariable "bmkhs_fltCtrlCollOut";
private _collFeather            = 0.0;

switch (_rotor get "type") do {
	case MAIN: {
		//The cyclic fades with the collective on the ground alone, for taxi: in the air it is all there - bmkhs_fnc_rotorVariables
		private _cyclicFade = _heli getVariable "bmkhs_cyclicFade";
		if (_cyclicFade isNotEqualTo [] && {[_heli] call bmkhs_fnc_stateOnGround}) then {
			_cyclicFade params ["_floorScale", "_collAtFloor", "_collAtFull"];
			private _scale = ([[[_collAtFloor, _floorScale], [_collAtFull, 1.0]], _heli getVariable "bmkhs_collectiveOutput"] call bmkhs_fnc_mathLinearInterp) select 1;
			//Fades about where the blades are level
			(_heli getVariable "bmkhs_cyclicNeutral") params ["_levelPitch", "_levelRoll"];
			_pitchInput = _levelPitch + ((_pitchInput - _levelPitch) * _scale);
			_rollInput  = _levelRoll  + ((_rollInput  - _levelRoll)  * _scale);
		};
		//A push rod is a straight line from one stop to the other
		_pitchFeather  = ([[[-1.0, _rotor get "pitchMin"], [1.0, _rotor get "pitchMax"]], _pitchInput] call bmkhs_fnc_mathLinearInterp) select 1;
		//The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
		_rollFeather   = -(([[[-1.0, _rotor get "rollMin"], [1.0, _rotor get "rollMax"]], -_rollInput] call bmkhs_fnc_mathLinearInterp) select 1);
		_collFeather   = ([[[0.0, _rotor get "collMin"], [1.0, _rotor get "collMax"]], _collInput] call bmkhs_fnc_mathLinearInterp) select 1;
	};
	case TAIL: {
		_collFeather   = ([[[-1.0, _rotor get "collMin"], [1.0, _rotor get "collMax"]], -_yawInput] call bmkhs_fnc_mathLinearInterp) select 1;
	};
};

[_pitchFeather, _rollFeather, _collFeather];
