/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBladeElementGroup

Description:
    A blade's elements worked one by one and put together as the one blade: their
    thrust, torque and moment about its hinge, summed. Unlike a wing's
    (bmkhs_fnc_aeroSurfaceGroup), each meets its own air before they are grouped.

Parameters:
    _heli, _rotorIndex, _bladeIndex
    _elements     - The blade's strips (bmkhs_fnc_rotorVariables)
    _theta        - Blade pitch at the mast, deg
    _V_climb      - The disc's speed along the mast, m/s, + up
    _V_fwd        - Its speed in its own plane, m/s
    _u            - The blade's share of that, m/s, + advancing
    _omega        - rad/s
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
    [thrust, N; the air's torque about the mast, Nm; moment about the hinge, Nm; what a degree more collective adds to the thrust, N]
    [Array]. Sets the blade's induced flow

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_rotorIndex", "_bladeIndex", "_elements", "_theta", "_V_climb", "_V_fwd", "_u", "_omega", "_sound", "_bladeRadius", "_numBlades", "_hinge", "_riseAtHinge", "_risePerM", "_section", "_ground", "_liftScale", "_wantPerDeg", "_rates"];

private _rho    = _heli getVariable "bmkhs_rho";
private _flows  = (_heli getVariable "bmkhs_rotorElementFlow") select _rotorIndex;
private _first  = _bladeIndex * count _elements;
private _thrust = 0.0;
private _torque = 0.0;
private _moment = 0.0;
private _perDeg = 0.0;
private _flow   = 0.0;
{
    private _index = _first + _forEachIndex;
    ([ _x
     , _flows select _index
     , _theta
     , _V_climb
     , _V_fwd
     , _u
     , _omega
     , _rho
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
     , _rates ] call bmkhs_fnc_rotorBladeElement)
        params ["_elementThrust", "_elementTorque", "_elementMoment", "_elementPerDeg", "_vi"];

    _flows set [_index, _vi];
    _thrust = _thrust + _elementThrust;
    _torque = _torque + _elementTorque;
    _moment = _moment + _elementMoment;
    _perDeg = _perDeg + _elementPerDeg;
    _flow   = _flow + (_vi * (_x select 4));
} forEach _elements;

//The mean over the blade's part of the disc, for the ground effect and the wake
[_heli, "bmkhs_rotorInducedFlow", _rotorIndex, _bladeIndex, _flow] call bmkhs_fnc_utilSetMultiArrayVariable;

[_thrust, _torque, _moment, _perDeg]
