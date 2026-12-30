/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBlade

Description:
    One blade, worked at its 75% radius point: pitch, local velocity, induced
    velocity, lift and drag, and from them the thrust and torque, applied there.
    The maths is fn_exampleRotor's, vetted against the author's spreadsheet.

    The blade is hinged, so its lift does not lift the hub by its arm: the
    aircraft gets the pull at the hinge, and the lift's moment goes to the
    coning and flapping (bmkhs_fnc_rotorConeDynamics, _rotorFlapDynamics).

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
    _airfoilTable, _airfoilMachs - Its section (bmkhs_fnc_airfoilCoefs)
    _bladeRadius, _bladeChord - m
    _rootAngle, _bladeTwist   - deg
    _collFeather, _pitchFeather, _rollFeather - Blade pitch from the controls, deg
    _ground      - The share of the induced flow the ground leaves
    _torqueScale - The pack's torque correction at this airspeed
    _momentum    - What its own momentum adds to its torque about the mast, Nm
    _liftScale, _linked - What damage leaves of its lift, and whether its pitch link holds (bmkhs_fnc_rotorDamageSolver)

Returns:
    Nothing. Adds to the rotor's thrust and torque, sets the blade's flap moment

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_bladeIndex", "_deltaTime", "_numBlades", "_hingePos", "_hinge", "_flapRate", "_hingePull", "_uVec", "_bladeDir", "_bladeUp", "_travelDir", "_psi", "_omega", "_airfoilTable", "_airfoilMachs", "_bladeRadius", "_bladeChord", "_rootAngle", "_bladeTwist", "_collFeather", "_pitchFeather", "_rollFeather", "_ground", "_torqueScale", "_momentum", "_liftScale", "_linked"];

private _airDensity   = _heli getVariable "bmkhs_rho";
private _radius_75    = _bladeRadius * 0.75;
private _bladePos     = _hingePos vectorAdd (_bladeDir vectorMultiply (_radius_75 - _hinge));

//Blade pitch at 75% radius. A blade is highest a quarter turn after its lift, so the cyclic goes in a quarter turn before:
//forward stick lowers the nose of the disc from the sides, left stick its left from the nose and tail
private _theta        = _rootAngle + _collFeather + (_bladeTwist * 0.75)
                      - (_pitchFeather * (sin _psi))
                      + (_rollFeather  * (cos _psi));

//The disc's velocity through the air, along the mast and across it, the same for every blade
private _heliCom      = getCenterOfMass _heli;
private _velModel     = _heli getVariable "bmkhs_velModelSpace";
private _V_climb      = _velModel vectorDotProduct _uVec;
private _V_fwd        = vectorMagnitude (_velModel vectorDiff (_uVec vectorMultiply _V_climb));
//This blade's share of the forward speed, m/s: more air over it advancing, less retreating
private _u            = _velModel vectorDotProduct _travelDir;
//The blade point's own, m/s, + up: its flapping, the forward speed meeting it at its flap angle, and the aircraft's turning.
//The rates are left-handed
private _turnVel      = (_heli getVariable "bmkhs_angVelModelSpace") vectorCrossProduct (_bladePos vectorDiff _heliCom);
private _bladeVel     = (_flapRate * (_radius_75 - _hinge)) + ((_velModel vectorDotProduct _bladeUp) - _V_climb) - (_turnVel vectorDotProduct _bladeUp);

private _V_tip        = _omega * _bladeRadius;
private _v_75         = ((_omega * _radius_75) + _u) max 1.0;
private _mach         = _v_75 / (sqrt (HEAT_RATIO_AIR * GAS_CONSTANT_DRY_AIR * ((_heli getVariable "bmkhs_fat") + DEG_C_TO_KELVIN)));
private _area         = _bladeRadius * _bladeChord;
private _sweptArea    = (pi * _bladeRadius^2) / _numBlades;

//Blade lift for a lift coefficient of 1, N, and the same over 2 rho A of the blade's share of the disc
private _liftPerCl    = 0.5 * _airDensity * (((_V_tip^2) / 3.0) + (_V_tip * _u) + (_u^2)) * _area;
private _k            = _liftPerCl / (2 * _airDensity * _sweptArea);

([ _heli
  , _rotorIndex
  , _bladeIndex
  , _theta
  , _V_climb
  , _V_fwd
  , _bladeVel
  , _v_75
  , _k
  , _airfoilTable
  , _airfoilMachs
  , _mach
  , _ground ] call bmkhs_fnc_rotorInducedFlowSolver)
    params ["_vi", "_liftCoef", "_dragCoef", "_liftSlope", "_dragSlope"];

//All the air the blade meets: the disc's climb, the induced flow and its own motion
private _airAngle     = (_V_climb + _vi + _bladeVel) atan2 _v_75;

private _inflowAngle  = (_V_climb + _vi) atan2 _v_75;
private _lift         = _liftPerCl * _liftCoef * _liftScale;
private _drag         = _liftPerCl * _dragCoef;

//Thrust along the blade's normal, N, and torque about the mast, Nm - both act at the 75% radius point
private _thrust       = (_lift * (cos _inflowAngle)) - (_drag * (sin _inflowAngle));
//The lift leaned by all that air, and the drag (Padfield, Helicopter Flight Dynamics, eqs 3.25 and 3.111), then its own momentum. The pack's
//correction is on both: what the air puts into a blade's flapping, its momentum gives back
private _torque       = ((((_lift * (sin _airAngle)) + (_drag * (cos _airAngle))) * _radius_75) + _momentum) * _torqueScale;

//The aircraft gets the pull at the hinge, along the flapped blade's normal, and the torque's drag at 75% radius
private _thrustVector = (_bladeUp vectorMultiply (_thrust + _hingePull)) vectorMultiply _deltaTime;
private _dragVector   = _travelDir vectorMultiply (-(_torque / _radius_75) * _deltaTime);
[_heli, _thrustVector, _hingePos] call bmkhs_fnc_utilAddForce;
[_heli, _dragVector,   _bladePos] call bmkhs_fnc_utilAddForce;

[_heli, "bmkhs_rotorThrustAccum",    _rotorIndex, ((_heli getVariable "bmkhs_rotorThrustAccum")    select _rotorIndex) + _thrust] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorReactionTorque", _rotorIndex, ((_heli getVariable "bmkhs_rotorReactionTorque") select _rotorIndex) + _torque] call bmkhs_fnc_utilSetArrayVariable;
//What a degree more collective adds to that thrust, N, with the induced flow it draws settled: the solver's own equation and the thrust's,
//each by the blade's pitch. The proportional collective flies by it
if (bmkhs_proportionalCollective && {_linked} && {(((_heli getVariable "bmkhs_rotors") select _rotorIndex) get "type") == MAIN}) then {
    private _through   = _V_climb + _vi;
    private _wake      = (sqrt (_V_fwd^2 + _through^2)) max 1.0;
    private _airPerMps = deg (_v_75 / (_v_75^2 + (_through + _bladeVel)^2));
    private _flowPer   = _ground * _k * _liftSlope / (_wake + (_vi * _through / _wake) + (_k * _liftSlope * _ground * _airPerMps));
    private _aoaPer    = 1.0 - (_airPerMps * _flowPer);
    private _perDeg    = _liftPerCl * ((((_liftSlope * (cos _inflowAngle)) - (_dragSlope * (sin _inflowAngle))) * _aoaPer)
                       - (((_liftCoef * (sin _inflowAngle)) + (_dragCoef * (cos _inflowAngle))) * _flowPer * _v_75 / (_v_75^2 + _through^2)));
    [_heli, "bmkhs_rotorThrustPerDeg", _rotorIndex, ((_heli getVariable "bmkhs_rotorThrustPerDeg") select _rotorIndex) + (_perDeg * _liftScale)] call bmkhs_fnc_utilSetArrayVariable;
};
[_heli, "bmkhs_rotorFlapMoment", _rotorIndex, _bladeIndex, _thrust * (_radius_75 - _hinge)] call bmkhs_fnc_utilSetMultiArrayVariable;

//Two rows per blade under its name, as the simple rotor has them
if (BMKHS_FORCES_DEBUG) then {
    private _acc  = _heli getVariable "bmkhs_dbgForces";
    private _name = format ["%1%2 blade %3", ["main","tail"] select (_rotorIndex == 1), _rotorIndex, _bladeIndex];
    _acc pushBack [_name, _thrustVector, _hingePos vectorDiff _heliCom];
    _acc pushBack [_name, _dragVector,   _bladePos vectorDiff _heliCom];
    _heli setVariable ["bmkhs_dbgForces", _acc];
};

//As the simple rotor draws its own: lift and drag at the lift point, and the point marked
if (BMKHS_FM_DEBUG) then {
    [_heli, _bladePos, _bladePos vectorAdd (_bladeUp vectorMultiply (_thrust * _deltaTime / 100.0)), "green"] call bmkhs_fnc_debugDrawLine;
    [_heli, _bladePos, _bladePos vectorAdd (_dragVector vectorMultiply (1.0 / 100.0)), "red"] call bmkhs_fnc_debugDrawLine;
    [_heli, _bladePos, 0.5, "red"] call bmkhs_fnc_debugDrawCross;
};
