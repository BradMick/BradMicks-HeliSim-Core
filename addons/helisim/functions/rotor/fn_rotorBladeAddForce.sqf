/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBladeAddForce

Description:
    One blade's forces on the aircraft. The blade is hinged, so its lift does not
    lift the hub by its arm: the aircraft gets the pull at the hinge, along the
    flapped blade's normal, and the lift's moment goes to the coning and flapping
    (bmkhs_fnc_rotorConeDynamics, _rotorFlapDynamics). Its torque's drag acts at
    75% radius.

Parameters:
    _heli, _rotorIndex, _bladeIndex
    _deltaTime    - s
    _hingePos     - Its flap hinge, model space
    _hinge        - The hinge's distance from the mast, m
    _hingePull    - What its own motion adds to the pull at its hinge, N
    _bladeDir     - Out along the blade, flapped
    _bladeUp      - Its normal, flapped
    _travelDir    - The way it travels
    _bladeRadius  - m
    _thrust       - N
    _torque       - Nm about the mast
    _finBlockage  - What the fin in its air leaves of its push (bmkhs_fnc_rotorFinBlockageSolver)

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
params ["_heli", "_rotorIndex", "_bladeIndex", "_deltaTime", "_hingePos", "_hinge", "_hingePull", "_bladeDir", "_bladeUp", "_travelDir", "_bladeRadius", "_thrust", "_torque", "_finBlockage"];

private _radius_75    = _bladeRadius * 0.75;
private _bladePos     = _hingePos vectorAdd (_bladeDir vectorMultiply (_radius_75 - _hinge));

private _thrustVector = (_bladeUp vectorMultiply ((_thrust * _finBlockage) + _hingePull)) vectorMultiply _deltaTime;
private _dragVector   = _travelDir vectorMultiply (-(_torque / _radius_75) * _deltaTime);
[_heli, _thrustVector, _hingePos] call bmkhs_fnc_utilAddForce;
[_heli, _dragVector,   _bladePos] call bmkhs_fnc_utilAddForce;

//Two rows per blade under its name, as the simple rotor has them
if (BMKHS_FORCES_DEBUG) then {
    private _heliCom = getCenterOfMass _heli;
    private _acc     = _heli getVariable "bmkhs_dbgForces";
    private _name    = format ["%1%2 blade %3", ["main","tail"] select (_rotorIndex == 1), _rotorIndex, _bladeIndex];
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
