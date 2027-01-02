/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBlade

Description:
    One blade, the container of its elements: where it is and how it moves, what
    its elements make together, then its torque and the forces on the aircraft.

Parameters:
    _heli, _rotorIndex, _bladeIndex
    _deltaTime    - s
    _numBlades    - Blades on this rotor
    _hingePos     - Its flap hinge, model space
    _hinge        - The hinge's distance from the mast, m
    _flapRate     - How fast it flaps, rad/s, + up
    _hingePull    - What its own motion adds to the pull at its hinge, N
    _uVec         - Up along the mast
    _bladeDir     - Out along the blade, flapped
    _bladeUp      - Its normal, flapped
    _travelDir    - The way it travels
    _psi          - Azimuth, deg: 0 tail, 90 the advancing side
    _omega        - rad/s
    _section      - Its airfoil section (bmkhs_fnc_airfoilCoefs)
    _bladeRadius  - m
    _elements     - Its strips (bmkhs_fnc_rotorVariables)
    _rootAngle    - deg
    _collFeather, _pitchFeather, _rollFeather - Blade pitch from the controls, deg
    _ground      - The share of the induced flow the ground leaves
    _torqueScale - The pack's torque correction at this airspeed
    _momentum    - What its own momentum adds to its torque about the mast, Nm
    _liftScale, _linked - What damage leaves of its lift, and whether its pitch link holds (bmkhs_fnc_rotorDamageSolver)
    _flapAngle, _flapAccel - rad, rad/s2, + up
    _finBlockage - What the fin in its air leaves of its push on the aircraft (bmkhs_fnc_rotorFinBlockageSolver)

Returns:
    Nothing. Adds to the rotor's thrust and torque, sets the blade's flap moment

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_bladeIndex", "_deltaTime", "_numBlades", "_hingePos", "_hinge", "_flapRate", "_hingePull", "_uVec", "_bladeDir", "_bladeUp", "_travelDir", "_psi", "_omega", "_section", "_bladeRadius", "_elements", "_rootAngle", "_collFeather", "_pitchFeather", "_rollFeather", "_ground", "_torqueScale", "_momentum", "_liftScale", "_linked", "_flapAngle", "_flapAccel", "_finBlockage"];

//Blade pitch at the mast, each element's twist to come. A blade is highest a quarter turn after its lift, so the cyclic goes in a quarter turn
//before: forward stick lowers the nose of the disc from the sides, left stick its left from the nose and tail
private _theta        = _rootAngle + _collFeather
                      - (_pitchFeather * (sin _psi))
                      + (_rollFeather  * (cos _psi));

//The disc's velocity through the air, along the mast and across it, the same for every blade
private _velModel     = _heli getVariable "bmkhs_velModelSpace";
private _V_climb      = _velModel vectorDotProduct _uVec;
private _V_fwd        = vectorMagnitude (_velModel vectorDiff (_uVec vectorMultiply _V_climb));
//This blade's share of the forward speed, m/s: more air over it advancing, less retreating
private _u            = _velModel vectorDotProduct _travelDir;
private _sound        = sqrt (HEAT_RATIO_AIR * GAS_CONSTANT_DRY_AIR * ((_heli getVariable "bmkhs_fat") + DEG_C_TO_KELVIN));

//The blade's own, m/s, + up, at its hinge and what each m out from there adds: its flapping, the forward speed meeting it at its flap angle,
//and the aircraft's turning. The rates are left-handed
private _angVel       = _heli getVariable "bmkhs_angVelModelSpace";
private _riseAtHinge  = ((_velModel vectorDotProduct _bladeUp) - _V_climb) - ((_angVel vectorCrossProduct (_hingePos vectorDiff (getCenterOfMass _heli))) vectorDotProduct _bladeUp);
private _risePerM     = _flapRate - ((_angVel vectorCrossProduct _bladeDir) vectorDotProduct _bladeUp);

//How fast all of it changes as the blade goes round, for the dynamic stall: its pitch, rad/s, the air along its travel, m/s2, and its own speed
//along the mast at the hinge and by each m out. Then the air's speed in along it, for the yawed flow
private _out          = _velModel vectorDotProduct _bladeDir;
private _rates        = [
    -_omega * (rad ((_pitchFeather * (cos _psi)) + (_rollFeather * (sin _psi)))),
    -_omega * _out,
    -((_omega * _u * _flapAngle) + (_out * _flapRate)),
    _flapAccel - (_omega * ((_angVel vectorCrossProduct _travelDir) vectorDotProduct _bladeUp)),
    _out
];

//What a degree more collective adds is wanted of a main rotor, with the proportional collective
private _wantPerDeg   = bmkhs_proportionalCollective && {_linked} && {(((_heli getVariable "bmkhs_rotors") select _rotorIndex) get "type") == MAIN};

([ _heli
 , _rotorIndex
 , _bladeIndex
 , _elements
 , _theta
 , _V_climb
 , _V_fwd
 , _u
 , _omega
 , _sound
 , _bladeRadius
 , _numBlades
 , _hinge
 , _riseAtHinge
 , _risePerM
 , _section
 , _ground
 , _liftScale
 , _wantPerDeg
 , _rates ] call bmkhs_fnc_rotorBladeElementGroup)
    params ["_thrust", "_airTorque", "_flapMoment", "_perDeg"];

//The air's torque, then the blade's own momentum. The pack's correction is on both: what the air puts into a blade's flapping, its momentum
//gives back
private _torque       = (_airTorque + _momentum) * _torqueScale;

[_heli, "bmkhs_rotorThrustAccum",    _rotorIndex, ((_heli getVariable "bmkhs_rotorThrustAccum")    select _rotorIndex) + _thrust] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorReactionTorque", _rotorIndex, ((_heli getVariable "bmkhs_rotorReactionTorque") select _rotorIndex) + _torque] call bmkhs_fnc_utilSetArrayVariable;
if (_wantPerDeg) then {
    [_heli, "bmkhs_rotorThrustPerDeg", _rotorIndex, ((_heli getVariable "bmkhs_rotorThrustPerDeg") select _rotorIndex) + _perDeg] call bmkhs_fnc_utilSetArrayVariable;
};
[_heli, "bmkhs_rotorFlapMoment", _rotorIndex, _bladeIndex, _flapMoment] call bmkhs_fnc_utilSetMultiArrayVariable;

[_heli, _rotorIndex, _bladeIndex, _deltaTime, _hingePos, _hinge, _hingePull, _bladeDir, _bladeUp, _travelDir, _bladeRadius, _thrust, _torque, _finBlockage] call bmkhs_fnc_rotorBladeAddForce;
