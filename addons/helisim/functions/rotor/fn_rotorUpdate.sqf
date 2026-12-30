#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli"];

if (!local _heli) exitWith {};

private _numRotor      = _heli getVariable "bmkhs_numRotors";
//Said at init - bmkhs_fnc_rotorVariables
if !(_heli getVariable "bmkhs_rotorConfigured") exitWith {};
private _pivot         = _heli getVariable "bmkhs_rotorPivot";
private _rot           = _heli getVariable "bmkhs_rotorRotation";
private _type          = _heli getVariable "bmkhs_rotorType";
private _dir           = _heli getVariable "bmkhs_rotorDirection";
private _numBlades     = _heli getVariable "bmkhs_rotorNumBlades";
private _mastLength    = _heli getVariable "bmkhs_rotorMastLength";
private _gearRatio     = _heli getVariable "bmkhs_rotorGearRatioArr";
private _delta3        = _heli getVariable "bmkhs_rotorDelta3";
//Each rotor names its section; resolve to tables once rather than per blade.
private _rotorAirfoil  = _heli getVariable ["bmkhs_rotorAirfoil", []];
private _airfoilTable  = [];
{
    _airfoilTable pushBack ([_heli, _x, format ["rotor %1", _forEachIndex + 1]] call bmkhs_fnc_airfoilGet);
} forEach _rotorAirfoil;
private _airfoilMachs  = _rotorAirfoil apply { (_heli getVariable "bmkhs_airfoilMachs") getOrDefault [_x, []] };
private _bladeLength   = _heli getVariable "bmkhs_rotorBladeLength";
private _bladeChord    = _heli getVariable "bmkhs_rotorBladeChordArr";
private _bladeRootAngle = _heli getVariable "bmkhs_rotorBladeRootAngle";
private _bladeTwist    = _heli getVariable "bmkhs_rotorBladeTwist";
private _bladeMass     = _heli getVariable "bmkhs_rotorBladeMassArr";
private _hingeOffset   = _heli getVariable "bmkhs_rotorHingeOffset";
private _droopAngle    = _heli getVariable "bmkhs_rotorDroopAngle";

private _pitchMin      = _heli getVariable "bmkhs_rotorPitchMin";
private _pitchMid      = _heli getVariable "bmkhs_rotorPitchMid";
private _pitchMax      = _heli getVariable "bmkhs_rotorPitchMax";
private _rollMin       = _heli getVariable "bmkhs_rotorRollMin";
private _rollMid       = _heli getVariable "bmkhs_rotorRollMid";
private _rollMax       = _heli getVariable "bmkhs_rotorRollMax";
private _collMin       = _heli getVariable "bmkhs_rotorCollMin";
private _collMid       = _heli getVariable "bmkhs_rotorCollMid";
private _collMax       = _heli getVariable "bmkhs_rotorCollMax";
private _animSource    = _heli getVariable "bmkhs_rotorAnimSource";
//The main rotor's alone
private _groundEffect  = _heli getVariable "bmkhs_rotorGroundEffect";
private _torqueCorrection = _heli getVariable "bmkhs_rotorTorqueCorrection";
private _sideForceCorr = _heli getVariable "bmkhs_rotorSideForceCorrection";
private _hitPoint      = _heli getVariable "bmkhs_rotorHitPoint";
//How the model behaves, not what the aircraft is, so it stays in Core
private _dmgThreshold  = [ 0.99
                         , 0.85];

for "_rotorIndex" from 0 to (_numRotor - 1) do {
    [ _heli
    , _rotorIndex
    , _pivot         select _rotorIndex
    , _rot           select _rotorIndex
    , _type          select _rotorIndex
    , _dir           select _rotorIndex
    , _numBlades     select _rotorIndex
    , _mastLength    select _rotorIndex
    , _gearRatio     select _rotorIndex
    , _delta3        select _rotorIndex
    , _airfoilTable  select _rotorIndex
    , _airfoilMachs  select _rotorIndex
    , _bladeLength   select _rotorIndex
    , _bladeChord    select _rotorIndex
    , _bladeRootAngle select _rotorIndex
    , _bladeTwist    select _rotorIndex
    , _bladeMass     select _rotorIndex
    , _hingeOffset   select _rotorIndex
    , _droopAngle    select _rotorIndex
    , _pitchMin      select _rotorIndex
    , _pitchMid      select _rotorIndex
    , _pitchMax      select _rotorIndex
    , _rollMin       select _rotorIndex
    , _rollMid       select _rotorIndex
    , _rollMax       select _rotorIndex
    , _collMin       select _rotorIndex
    , _collMid       select _rotorIndex
    , _collMax       select _rotorIndex
    , _animSource    select _rotorIndex
    , _hitPoint      select _rotorIndex
    , _dmgThreshold  select _rotorIndex
    , [0.0, _groundEffect]   select ((_type select _rotorIndex) == MAIN)
    , [[], _torqueCorrection] select ((_type select _rotorIndex) == MAIN)
    , [[], _sideForceCorr]    select ((_type select _rotorIndex) == MAIN)
    ] call bmkhs_fnc_rotor;
};

[_heli] call bmkhs_fnc_rotorEffects;
