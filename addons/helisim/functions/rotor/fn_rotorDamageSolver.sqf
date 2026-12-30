/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorDamageSolver

Description:
    What a rotor's damage leaves of it. The rotor is gone when its damageRole is
    (RTR_DMG_THRESH), and a tail rotor when the fin or the boom that carries it
    is. A main rotor's blades fail one at a time, as G-stress has them
    (bmkhs_bladeState, bmkhs_fnc_damageGStress):

        out of track  it lifts more or less than the others, by its track error
        tip cap gone  the same, and it lifts a little less
        pitch link    it flies at the bottom of the collective, with no cyclic
        separated     no blade: the pull of the ones left has nothing against it
                      and shakes the hub round

Parameters:
    _heli, _rotorIndex, _rotor
    _omega       - rad/s
    _pos         - The hub, model space, m
    _rVec, _uVec - The mast's frame
    _azimuth     - The first blade's, deg

Returns:
    [whether the rotor is gone, a blade: [times its lift, whether its pitch link holds, whether it is there]] [Array]
    Applies the pull of the missing blades. Publishes it, N - bmkhs_rtrImbalance

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
#include "\bmkhs_helisim\functions\damage\gStress.hpp"
params ["_heli", "_rotorIndex", "_rotor", "_omega", "_pos", "_rVec", "_uVec", "_azimuth"];

private _tailGone  = ((_heli getVariable "bmkhs_partsLost") findIf { _x in ["verticalFin", "tailboom"] }) > -1;
private _destroyed = (([_heli, _rotor get "damageRole"] call bmkhs_fnc_damageGet) > RTR_DMG_THRESH)
                     || {_tailGone && {(_rotor get "type") == TAIL}};

private _states    = (_heli getVariable "bmkhs_bladeState") select _rotorIndex;
private _numBlades = _rotor get "numBlades";
private _radius    = _rotor get "bladeRadius";
private _pull      = (_rotor get "bladeMass") * (_radius * BLADE_CG_FRACTION) * (_omega * _omega);
private _imbalance = [0.0, 0.0, 0.0];
private _blades    = [];
for "_i" from 0 to (_numBlades - 1) do {
    (_states param [_i, [BLADE_OK, 0.0]]) params ["_mode", "_track"];
    private _lift = switch (_mode) do {
        case BLADE_OUT_OF_TRACK: { 1.0 + _track };
        case BLADE_TIP_CAP:      { (1.0 + _track) * BLADE_TIP_CAP_LIFT };
        default                  { 1.0 };
    };
    _blades pushBack [_lift, _mode != BLADE_PC_LINK, _mode != BLADE_SEPARATED];
    if (_mode == BLADE_SEPARATED && {!_destroyed}) then {
        private _radial = [_rVec, _uVec, _azimuth + (_i * 360.0 / _numBlades)] call bmkhs_fnc_mathVectorRotateAroundAxis;
        _imbalance = _imbalance vectorDiff (_radial vectorMultiply _pull);
    };
};
if (_imbalance isNotEqualTo [0.0, 0.0, 0.0]) then {
    private _force = _imbalance vectorMultiply (_heli getVariable "bmkhs_deltaTime");
    [_heli, _force, _pos] call bmkhs_fnc_utilAddForce;
    if (BMKHS_FORCES_DEBUG) then {
        private _acc = _heli getVariable "bmkhs_dbgForces";
        _acc pushBack [format ["%1%2 imbalance", ["main", "tail"] select ((_rotor get "type") == TAIL), _rotorIndex], _force, _pos vectorDiff (getCenterOfMass _heli)];
        _heli setVariable ["bmkhs_dbgForces", _acc];
    };
};
[_heli, "bmkhs_rtrImbalance", _rotorIndex, vectorMagnitude _imbalance] call bmkhs_fnc_utilSetArrayVariable;

[_destroyed, _blades]
