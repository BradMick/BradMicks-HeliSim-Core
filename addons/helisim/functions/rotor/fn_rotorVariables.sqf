/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorVariables

Description:
    Defines core rotor variables.

Parameters:
    _heli - The helicopter to get information from [Unit].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
params ["_heli", "_config"];

//CONFIG - what the aircraft IS. Per-rotor arrays, index 0 = main, 1 = tail.
_heli setVariable ["bmkhs_numRotors",          getNumber (_config >> "numRotors")];
_heli setVariable ["bmkhs_rotorType",          getArray  (_config >> "rotorType")];
_heli setVariable ["bmkhs_rotorDirection",     getArray  (_config >> "rotorDirection")];
_heli setVariable ["bmkhs_rotorNumBlades",     getArray  (_config >> "rotorNumBlades")];
_heli setVariable ["bmkhs_rotorMastLength",    getArray  (_config >> "rotorMastLength")];
_heli setVariable ["bmkhs_rotorGearRatioArr",  getArray  (_config >> "rotorGearRatio")];
_heli setVariable ["bmkhs_rotorPivot",         getArray  (_config >> "rotorPivot")];
_heli setVariable ["bmkhs_rotorRotation",      getArray  (_config >> "rotorRotation")];
_heli setVariable ["bmkhs_rotorAirfoil",       getArray  (_config >> "rotorAirfoil")];
_heli setVariable ["bmkhs_rotorBladeLength",   getArray  (_config >> "rotorBladeLength")];
_heli setVariable ["bmkhs_rotorBladeChordArr", getArray  (_config >> "rotorBladeChord")];
_heli setVariable ["bmkhs_rotorBladeRootAngle", getArray (_config >> "rotorBladeRootAngle")];
_heli setVariable ["bmkhs_rotorBladeTwist",    getArray  (_config >> "rotorBladeTwist")];
_heli setVariable ["bmkhs_rotorBladeMassArr",  getArray  (_config >> "rotorBladeMass")];
_heli setVariable ["bmkhs_rotorHingeOffset",   getArray  (_config >> "rotorHingeOffset")];
_heli setVariable ["bmkhs_rotorDroopAngle",    getArray  (_config >> "rotorDroopAngle")];
_heli setVariable ["bmkhs_rotorDelta3",        getArray  (_config >> "rotorDelta3")];
_heli setVariable ["bmkhs_rotorPitchMin",      getArray  (_config >> "rotorPitchMin")];
_heli setVariable ["bmkhs_rotorPitchMid",      getArray  (_config >> "rotorPitchMid")];
_heli setVariable ["bmkhs_rotorPitchMax",      getArray  (_config >> "rotorPitchMax")];
_heli setVariable ["bmkhs_rotorRollMin",       getArray  (_config >> "rotorRollMin")];
_heli setVariable ["bmkhs_rotorRollMid",       getArray  (_config >> "rotorRollMid")];
_heli setVariable ["bmkhs_rotorRollMax",       getArray  (_config >> "rotorRollMax")];
_heli setVariable ["bmkhs_rotorCollMin",       getArray  (_config >> "rotorCollMin")];
_heli setVariable ["bmkhs_rotorCollMid",       getArray  (_config >> "rotorCollMid")];
_heli setVariable ["bmkhs_rotorCollMax",       getArray  (_config >> "rotorCollMax")];
_heli setVariable ["bmkhs_rotorAnimSource",    getArray  (_config >> "rotorAnimSource")];
_heli setVariable ["bmkhs_rotorHitPoint",      getArray  (_config >> "rotorHitPoint")];
//Optional, the main rotor's: how strong the ground is under it; its torque against the chart's; its side force, a share of its torque over
//its radius. The last two by airspeed - kt in the pack, held in m/s
_heli setVariable ["bmkhs_rotorGroundEffect",     getNumber (_config >> "rotorGroundEffect")];
_heli setVariable ["bmkhs_rotorTorqueCorrection", (getArray (_config >> "rotorTorqueCorrection")) apply { [(_x select 0) * KNOTS_TO_MPS, _x select 1] }];

_heli setVariable ["bmkhs_rotorSideForceCorrection", (getArray (_config >> "rotorSideForceCorrection")) apply { [(_x select 0) * KNOTS_TO_MPS, _x select 1] }];

//RUNTIME STATE - accumulators and filter state the model carries frame to frame.
//Static arrays sized for up to 6 rotors, indexed by rotor index.
// Per-blade accumulated aerodynamic flap moments (N·m), one 4-element array per rotor
_heli setVariable ["bmkhs_rotorFlapMoment", (getArray (_config >> "rotorNumBlades")) apply { private _each = []; _each resize [_x, 0.0]; _each }];
// Azimuth (degrees) at which each virtual blade's moment was computed
_heli setVariable ["bmkhs_rotorBladeAzimuth", (getArray (_config >> "rotorNumBlades")) apply { private _each = []; _each resize [_x, 0.0]; _each }];
// Induced velocity (m/s), one per blade, carried from frame to frame - the first frame's is a guess to start from
_heli setVariable ["bmkhs_rotorInducedFlow", (getArray (_config >> "rotorNumBlades")) apply {
    private _vi = [];
    _vi resize [_x, 5.0];
    _vi
}];
// Accumulated aerodynamic drag torque reaction on fuselage (N·m), one scalar per rotor
_heli setVariable ["bmkhs_rotorReactionTorque", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
// Accumulated rotor thrust (N) per rotor — sum of all element lift across all blades this frame
_heli setVariable ["bmkhs_rotorThrustAccum",    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
// Coning, deg, and its rate, rad/s, one per rotor. A main rotor starts on its droop stop
_heli setVariable ["bmkhs_rotorCone",     (_heli getVariable "bmkhs_rotorDroopAngle") apply { -_x }];
_heli setVariable ["bmkhs_rotorConeRate", (_heli getVariable "bmkhs_rotorDroopAngle") apply { 0.0 }];
// Disc tilt: {tail up, advancing side up} rad and their rates, rad/s, one set per rotor
_heli setVariable ["bmkhs_rotorFlap", (getArray (_config >> "rotorNumBlades")) apply { [0.0, 0.0, 0.0, 0.0] }];

// Blade pitch, deg: {mean, fore and aft cyclic, lateral cyclic}, one set per rotor
_heli setVariable ["bmkhs_rotorFeather", (getArray (_config >> "rotorNumBlades")) apply { [0.0, 0.0, 0.0] }];

//Without any of them the rotor does nothing - bmkhs_fnc_rotorUpdate
private _missing = ["rotorBladeRootAngle", "rotorHingeOffset", "rotorDroopAngle"] select { (count getArray (_config >> _x)) < (_heli getVariable "bmkhs_numRotors") };
_heli setVariable ["bmkhs_rotorConfigured", _missing isEqualTo []];
if (bmkhs_rotorModel == 1 && {_missing isNotEqualTo []}) then {
    (format ["[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing %1. The BET rotor does nothing.", _missing joinString ", "]) call bmkhs_fnc_utilConfigError;
};
