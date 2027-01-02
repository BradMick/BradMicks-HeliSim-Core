/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBladeElement

Description:
    One blade element, worked where its lift acts: its pitch, the air it meets,
    its induced velocity, lift and drag, and from them its thrust and torque.
    The maths is fn_exampleRotor's, vetted against the author's spreadsheet.

Parameters:
    _element      - [radius, m; chord, m; twist, deg; its part of the span, of that squared and cubed] (bmkhs_fnc_rotorVariables)
    _vi           - Its induced flow last frame, m/s
    _theta        - Blade pitch at the mast, deg
    _V_climb      - The disc's speed along the mast, m/s, + up
    _V_fwd        - Its speed in its own plane, m/s
    _u            - The blade's share of that, m/s, + advancing
    _omega        - rad/s
    _rho          - Air density, kg/m3
    _sound        - The speed of sound, m/s
    _bladeRadius  - m
    _numBlades    - Blades on this rotor
    _hinge        - The hinge's distance from the mast, m
    _riseAtHinge, _risePerM - The blade's own speed along the mast at its hinge, m/s, + up, and what each m out adds
    _section      - Its airfoil section
    _ground       - The share of the induced flow the ground leaves
    _liftScale    - What damage leaves of its lift
    _wantPerDeg   - Work out what a degree more collective adds
    _rates        - How fast its pitch, the air along it and its own speed change, and the air's speed in along it, m/s (bmkhs_fnc_rotorBlade)

Returns:
    [thrust, N; torque about the mast, Nm; moment about the hinge, Nm; what a degree more collective adds to the thrust, N; its induced flow,
    m/s] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_element", "_vi", "_theta", "_V_climb", "_V_fwd", "_u", "_omega", "_rho", "_sound", "_bladeRadius", "_numBlades", "_hinge", "_riseAtHinge", "_risePerM", "_section", "_ground", "_liftScale", "_wantPerDeg", "_rates"];
_element params ["_radius", "_chord", "_twist", "_span", "_spanSquared", "_spanCubed"];

private _arm          = _radius - _hinge;
//The air's speed along its travel, m/s. Inboard on the retreating side it comes from behind
private _v            = (_omega * _radius) + _u;
//Its own, m/s, + up
private _bladeVel     = _riseAtHinge + (_risePerM * _arm);

private _V_tip        = _omega * _bladeRadius;
private _sweptArea    = ((pi * _bladeRadius^2) / _numBlades) * _spanSquared;

//Its lift for a lift coefficient of 1, N, and the same over 2 rho A of its share of the disc
private _liftPerCl    = 0.5 * _rho * ((((_V_tip^2) / 3.0) * _spanCubed) + (_V_tip * _u * _spanSquared) + (_u^2 * _span)) * _bladeRadius * _chord;
private _k            = _liftPerCl / (2 * _rho * _sweptArea);

private _mach         = (abs _v) / _sound;

//How far its stall lags its angle, deg, at last frame's induced flow. None with the air from behind
private _lag          = 0.0;
if (_v > 0.0) then {
    _rates params ["_pitchRate", "_alongRate", "_riseRate", "_risePerMRate"];
    private _met  = _V_climb + (_ground * _vi) + _bladeVel;
    private _rate = _pitchRate - ((((_riseRate + (_risePerMRate * _arm)) * _v) - (_met * _alongRate)) / (_v^2 + _met^2));
    _lag = [_theta + _twist - (_met atan2 _v) - (_section select 4), _rate, _chord, _v, _mach] call bmkhs_fnc_rotorDynamicStallSolver;
};

//The air across it over all of it in its plane: the rest runs out along the blade
private _outward      = _rates select 4;
private _cosYaw       = ((abs _v) / ((sqrt (_v^2 + _outward^2)) max 1.0e-6)) max YAWED_COS_MIN;

([ _vi
 , _theta + _twist
 , _V_climb
 , _V_fwd
 , _bladeVel
 , _v
 , _k
 , _section
 , _mach
 , _ground
 , _lag
 , _cosYaw ] call bmkhs_fnc_rotorInducedFlowSolver)
    params ["_flow", "_liftCoef", "_dragCoef", "_liftSlope", "_dragSlope", "_viNew"];

//All the air it meets: the disc's climb, the induced flow and its own motion
private _through      = _V_climb + _flow;
private _airAngle     = (_through + _bladeVel) atan2 _v;
private _inflowAngle  = _through atan2 _v;
private _lift         = _liftPerCl * _liftCoef * _liftScale;
private _drag         = _liftPerCl * _dragCoef;

//Thrust along the blade's normal, N, and torque about the mast, Nm
private _thrust       = (_lift * (cos _inflowAngle)) - (_drag * (sin _inflowAngle));
//The lift leaned by all that air, and the drag (Padfield, Helicopter Flight Dynamics, eqs 3.25 and 3.111)
private _torque       = ((_lift * (sin _airAngle)) + (_drag * (cos _airAngle))) * _radius;

//The solver's own equation and the thrust's, each by the blade's pitch. The proportional collective flies by it
private _perDeg       = 0.0;
if (_wantPerDeg) then {
    private _upSlope   = [_liftSlope, -_liftSlope] select (_v < 0.0);
    private _wake      = (sqrt (_V_fwd^2 + _through^2)) max 1.0;
    private _airPerMps = deg (_v / (_v^2 + (_through + _bladeVel)^2));
    private _flowPer   = _ground * _k * _upSlope / (_wake + (_flow * _through / _wake) + (_k * _upSlope * _ground * _airPerMps));
    private _aoaPer    = 1.0 - (_airPerMps * _flowPer);
    _perDeg = _liftScale * _liftPerCl * ((((_liftSlope * (cos _inflowAngle)) - (_dragSlope * (sin _inflowAngle))) * _aoaPer)
            - (((_liftCoef * (sin _inflowAngle)) + (_dragCoef * (cos _inflowAngle))) * _flowPer * _v / (_v^2 + _through^2)));
};

[_thrust, _torque, _thrust * _arm, _perDeg, _viNew]
