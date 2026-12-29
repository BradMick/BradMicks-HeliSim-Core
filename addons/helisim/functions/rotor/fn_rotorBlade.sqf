/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBlade

Description:
    One blade, worked at its 75% radius point: pitch, local velocity, induced
    velocity, lift and drag, and from them the thrust and torque, applied there.
    The maths is fn_exampleRotor's, vetted against the author's spreadsheet.

    Induced velocity is kept per blade from the last frame and takes one Newton
    step a frame.

Parameters:
    _heli, _rotorIndex, _bladeIndex
    _deltaTime    - s
    _numBlades    - Blades on this rotor
    _hingePos     - Its flap hinge, model space
    _hinge        - The hinge's distance from the mast, m
    _flapRate     - How fast it flaps, rad/s, + up
    _uVec         - Up along the mast
    _bladeDir     - Out along the blade, flapped
    _bladeUp      - Its normal, flapped
    _travelDir    - The way it travels
    _psi          - Azimuth, deg: 0 tail, 90 the advancing side
    _omega        - rad/s
    _airfoilTable - [AoA deg, CL, CD] rows
    _bladeLength, _bladeChord - m
    _rootAngle, _bladeTwist   - deg
    _collFeather, _pitchFeather, _rollFeather - Blade pitch from the controls, deg

Returns:
    Nothing. Adds to the rotor's thrust and torque, sets the blade's flap moment

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
params ["_heli", "_rotorIndex", "_bladeIndex", "_deltaTime", "_numBlades", "_hingePos", "_hinge", "_flapRate", "_uVec", "_bladeDir", "_bladeUp", "_travelDir", "_psi", "_omega", "_airfoilTable", "_bladeLength", "_bladeChord", "_rootAngle", "_bladeTwist", "_collFeather", "_pitchFeather", "_rollFeather"];

private _airDensity   = _heli getVariable "bmkhs_rho";
private _radius_75    = _bladeLength * 0.75;
private _bladePos     = _hingePos vectorAdd (_bladeDir vectorMultiply (_radius_75 - _hinge));

//Blade pitch at 75% radius. Pitch works the nose and tail blades, roll the left and right
private _theta        = _rootAngle + _collFeather + (_bladeTwist * 0.75)
                      + (_pitchFeather * (cos _psi))
                      + (_rollFeather  * (sin _psi));

//The blade point's velocity through the air, the spin left out: along the mast the aircraft's, the same for every blade, and
//what its turning adds at this one. The rates are left-handed. Forward speed gives no blade more lift than another: it only
//goes into the induced velocity
private _heliCom      = getCenterOfMass _heli;
private _velModel     = _heli getVariable "bmkhs_velModelSpace";
private _turnVel      = (_heli getVariable "bmkhs_angVelModelSpace") vectorCrossProduct (_bladePos vectorDiff _heliCom);
private _axialVel     = _velModel vectorDotProduct _uVec;
private _V_climb      = _axialVel - ((_turnVel vectorDotProduct _bladeUp) * (_heli getVariable "bmkhs_rotorRateDampScalar"));
private _V_fwd        = vectorMagnitude (_velModel vectorDiff (_uVec vectorMultiply _axialVel));

//Its own flapping, m/s, + up: a rising blade meets the air at less of an angle. It is no part of the disc's climb
private _flapVel      = _flapRate * (_radius_75 - _hinge);

private _V_tip        = _omega * _bladeLength;
private _v_75         = _omega * _radius_75;
private _area         = _bladeLength * _bladeChord;
private _sweptArea    = (pi * _bladeLength^2) / _numBlades;

//Blade lift for a lift coefficient of 1, N, and the same over 2 rho A of the blade's share of the disc
private _liftPerCl    = 0.5 * _airDensity * ((_V_tip^2) / 3.0) * _area;
private _k            = _liftPerCl / (2 * _airDensity * _sweptArea);

//Induced velocity, m/s: a Newton step on vi * sqrt (V^2 + (Vc + vi)^2) = T / (2 rho A), the lift's own fall with vi in the slope
private _vi           = ((_heli getVariable "bmkhs_rotorInducedFlow") select _rotorIndex) select _bladeIndex;
private _s            = _V_climb + _vi;
private _w            = (sqrt (_V_fwd^2 + _s^2)) max 1.0;
private _aoa          = _theta - ((_s + _flapVel) atan2 _v_75);
([_airfoilTable, _aoa] call bmkhs_fnc_mathLinearInterp) params ["", "_liftCoef", "_dragCoef"];
_vi                   = _vi - ((_vi * _w) - (_k * (_liftCoef + (5.73 * _flapVel / _v_75)))) / (_w + (_vi * _s / _w) + (_k * 5.73 / _v_75));    //lift slope, 0.1 per deg
[_heli, "bmkhs_rotorInducedFlow", _rotorIndex, _bladeIndex, _vi] call bmkhs_fnc_utilSetMultiArrayVariable;

private _inflowAngle  = (_V_climb + _vi) atan2 _v_75;
private _lift         = _liftPerCl * _liftCoef;
private _drag         = _liftPerCl * _dragCoef;

//Thrust along the blade's normal, N, and torque about the mast, Nm - both act at the 75% radius point
private _thrust       = (_lift * (cos _inflowAngle)) - (_drag * (sin _inflowAngle));
private _torque       = ((_lift * (sin _inflowAngle)) + (_drag * (cos _inflowAngle))) * _radius_75;

private _thrustVector = _bladeUp   vectorMultiply (_thrust * _deltaTime);
private _dragVector   = _travelDir vectorMultiply (-(_torque / _radius_75) * _deltaTime);
[_heli, _thrustVector, _bladePos] call bmkhs_fnc_utilAddForce;
[_heli, _dragVector,   _bladePos] call bmkhs_fnc_utilAddForce;

[_heli, "bmkhs_rotorThrustAccum",    _rotorIndex, ((_heli getVariable "bmkhs_rotorThrustAccum")    select _rotorIndex) + _thrust] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorReactionTorque", _rotorIndex, ((_heli getVariable "bmkhs_rotorReactionTorque") select _rotorIndex) + _torque] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorFlapMoment", _rotorIndex, _bladeIndex, _thrust * (_radius_75 - _hinge)] call bmkhs_fnc_utilSetMultiArrayVariable;

//One row per blade under its name, as the simple rotor names its blades
if (BMKHS_FORCES_DEBUG) then {
    private _acc = _heli getVariable "bmkhs_dbgForces";
    _acc pushBack [format ["%1%2 blade %3", ["main","tail"] select (_rotorIndex == 1), _rotorIndex, _bladeIndex], _thrustVector vectorAdd _dragVector, _bladePos vectorDiff _heliCom];
    _heli setVariable ["bmkhs_dbgForces", _acc];
};

if (BMKHS_FM_DEBUG) then {
    [_heli, _bladePos, _bladePos vectorAdd (_thrustVector vectorMultiply (1.0 / 30.0)), "green"] call bmkhs_fnc_debugDrawLine;
    [_heli, _bladePos, _bladePos vectorAdd (_dragVector   vectorMultiply (1.0 / 30.0)), "red"]   call bmkhs_fnc_debugDrawLine;
};
