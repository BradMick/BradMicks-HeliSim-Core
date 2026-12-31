/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorWakeSolver

Description:
    The air the main rotor's wake adds at a surface behind it:
        skew = atan (V / |Vc + vi|) + the disc's tilt aft
        down = vi x the surface's rotorWakeDown at that skew and tilt
        aft  = vi x its rotorWakeAft
    The form is the UH-60 engineering simulation's (NASA CR-166309, 5.1.3 and
    5.3.2). vi is the blades' own, so the wake follows the thrust.

Parameters:
    _heli - The helicopter [Object]
    _surface - The surface, with rotorWakeDown and rotorWakeAft [HashMap]

Returns:
    The air added, model space, m/s [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_surface"];

private _down = _surface get "rotorWakeDown";
private _aft  = _surface get "rotorWakeAft";
if (_down isEqualTo [] && {_aft isEqualTo []}) exitWith { [0.0, 0.0, 0.0] };

private _rotors = _heli getVariable "bmkhs_rotors";
private _index  = _rotors findIf { (_x get "type") == MAIN };
//No thrust, no wake: stopped, or gone
if (_index < 0 || {((_heli getVariable "bmkhs_rtrThrust") select _index) <= 0.0}) exitWith { [0.0, 0.0, 0.0] };

//The induced flow of the rotor as a whole
private _blades = (_heli getVariable "bmkhs_rotorInducedFlow") select _index;
private _vi     = 0.0;
{ _vi = _vi + _x } forEach _blades;
_vi = _vi / (count _blades);

((_rotors select _index) get "rotation") params ["_p", "_r", "_y"];
private _fVec     = [[0.0, 1.0, 0.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _uVec     = [[0.0, 0.0, 1.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _velModel = _heli getVariable "bmkhs_velModelSpace";
private _V_climb  = _velModel vectorDotProduct _uVec;
private _V_fwd    = _velModel vectorDotProduct _fVec;

//The flap is + tail up, the tilt + aft
private _tilt = -(deg (((_heli getVariable "bmkhs_rotorFlap") select _index) select 0));
private _skew = (_V_fwd atan2 (abs (_V_climb + _vi))) + _tilt;

[ 0.0
, -(_vi * ([_aft,  _skew, _tilt] call bmkhs_fnc_mathLinearInterp2D))
, -(_vi * ([_down, _skew, _tilt] call bmkhs_fnc_mathLinearInterp2D)) ]
