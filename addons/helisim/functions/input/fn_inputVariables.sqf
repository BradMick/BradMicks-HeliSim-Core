/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputVariables

Description:
    Initialises the pilot input state - cyclic, pedal and collective.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli", "_config"];
#include "\bmkhs_helisim\functions\core\core.hpp"

//Cyclic and pedal input, per control scheme. The pedal's schemes are its own: a gamepad's
//pedal is a button, with the keys, where its stick is an axis, with the HOTAS.
{
    _x params ["_schemes", "_binds"];
    {
        private _scheme = _x;
        {
            _heli setVariable ["bmkhs_" + _scheme + _x + "Out", 0.0];
        } forEach _binds;
    } forEach _schemes;
} forEach [
    [["kb", "hotasGamepad", "mouse"], ["PitchForward", "PitchBackward", "RollLeft", "RollRight"]],
    [["kbGamepad", "hotas", "mouse"], ["PedalLeft", "PedalRight"]]
];
//Collective input
_heli setVariable ["bmkhs_heliCollectiveRaiseOut", 0.0];
_heli setVariable ["bmkhs_heliCollectiveLowerOut", 0.0];
//Where each axis that is not keys rested when another scheme last took it - inputScheme
{
    _heli setVariable ["bmkhs_" + _x + "Rest", 0.0];
} forEach ["hotasGamepadPitch", "mousePitch", "hotasGamepadRoll", "mouseRoll", "hotasPedal", "mousePedal", "hotasCollective"];

//What the player is asking for
_heli setVariable ["bmkhs_inputPitch",            0.0];
_heli setVariable ["bmkhs_inputRoll",             0.0];
_heli setVariable ["bmkhs_inputPedal",            0.0];
_heli setVariable ["bmkhs_inputPedalBind",        0.0];
_heli setVariable ["bmkhs_inputCollective",       0.0];
_heli setVariable ["bmkhs_inputCollectiveMoved",  false];
_heli setVariable ["bmkhs_inputCollectiveKey",    0];       //the key held: 1 up, -1 down, 0 neither
//What the rotors get
_heli setVariable ["bmkhs_fltCtrlPitchOut",       0.0];
_heli setVariable ["bmkhs_fltCtrlRollOut",        0.0];
_heli setVariable ["bmkhs_fltCtrlYawOut",         0.0];
_heli setVariable ["bmkhs_fltCtrlCollOut",        0.0];

_heli setVariable ["bmkhs_cyclicFwdAft",          0.0];
_heli setVariable ["bmkhs_cyclicPitchValue",      0.0];
_heli setVariable ["bmkhs_prevCyclicPitchValue",  0.0];

_heli setVariable ["bmkhs_cyclicLeftRight",       0.0];
_heli setVariable ["bmkhs_cyclicRollValue",       0.0];
_heli setVariable ["bmkhs_prevCyclicRollValue",   0.0];

_heli setVariable ["bmkhs_pedalLeftRight",        0.0];
_heli setVariable ["bmkhs_pedalYawValue",         0.0];
_heli setVariable ["bmkhs_prevPedalYawValue",     0.0];

_heli setVariable ["bmkhs_collectiveOutput",      0.0];
//The collective held where it is until the pilot's meets it - a flight director vertical mode, or placed running in trim
_heli setVariable ["bmkhs_collectivePickup",      false];

//Input state
_heli setVariable ["bmkhs_kbStickyInterupt",     false];
_heli setVariable ["bmkhs_flightControlLockOut", false];
_heli setVariable ["bmkhs_kbHeliCollectiveRaiseOut", 0.0];
_heli setVariable ["bmkhs_kbHeliCollectiveLowerOut", 0.0];

//Proportional collective
_heli setVariable ["bmkhs_propCollState",     "off"];   //off | standby | ground | climb | descend | level | hold | cruise | lowering | direct
_heli setVariable ["bmkhs_propCollLever",     0.0];     //where it has the lever
_heli setVariable ["bmkhs_propCollTqLagged",  0.0];     //the torque asked of the engines, PROPCOLL_TQ_LAG behind, Nm
_heli setVariable ["bmkhs_propCollCmd",       0.0];     //climb asked for, m/s
_heli setVariable ["bmkhs_propCollClimbPrev", 0.0];     //climb last frame, m/s
_heli setVariable ["bmkhs_propCollPress",     0.0];     //the lever when the key went down
_heli setVariable ["bmkhs_propCollLevelTime", 0.0];     //s leveling off
_heli setVariable ["bmkhs_propCollSlow",      true];    //slow enough to hold a height
_heli setVariable ["bmkhs_propCollHeight",    0.0];     //the height held, m AGL
_heli setVariable ["bmkhs_propCollRising",    false];   //off the ground or climbing on the key, and not yet leveled
_heli setVariable ["bmkhs_propCollBank",      0.0];     //lever added for the bank
_heli setVariable ["bmkhs_propCollRoom",      1.0];     //room to the limit that stops the lever and the pedal, in bands of it
_heli setVariable ["bmkhs_propCollEasing",    false];   //that limit's time has run out: back under it slowly
_heli setVariable ["bmkhs_propCollWindows",   createHashMap];   //the time used over each limit: [s, run out] by tier

//Rate command resting: the FMC has the axis
_heli setVariable ["bmkhs_rateCommandPitchRest", false];
_heli setVariable ["bmkhs_rateCommandRollRest",  false];
//Keyboard rate command: the attitude held, how long the key has been down, the rate asked for, the gains.
//The rates a tap and a hold ask are the rotors': bmkhs_fnc_rotorVariables
{
    _heli setVariable ["bmkhs_rateCommand" + _x + "Ref",  0.0];
    _heli setVariable ["bmkhs_rateCommand" + _x + "Held", 0.0];
    _heli setVariable ["bmkhs_rateCommand" + _x + "On",   false];
    _heli setVariable ["bmkhs_rateCommand" + _x + "Rate", 0.0];
    _heli setVariable ["bmkhs_rateCommand" + _x + "Settled", 0.0];
    private _gains = getArray (_config >> ("pidRateCommand" + _x));
    if (count _gains != 4) then {
        format ["[BMKHS] INPUT CONFIG ERROR: pidRateCommand%1[] {kp, ki, kd, limit} is missing. The rate command does nothing on that axis.", _x] call bmkhs_fnc_utilConfigError;
        _gains = [0, 0, 0, 0];
    };
    _heli setVariable ["bmkhs_pid_rateCommand" + _x, _gains call bmkhs_fnc_pidCreate];
} forEach ["Pitch", "Roll", "Yaw"];

//Auto taxi. The gains matter only with wheels; wheels declared without the row is a config error.
_heli setVariable ["bmkhs_autoTaxiRegime",     "off"];   //off | taxi | takeoff | climb
_heli setVariable ["bmkhs_autoTaxiSpd",        0.0];     //taxi speed held, m/s + forward
_heli setVariable ["bmkhs_autoTaxiOut",        0.0];     //its cyclic
_heli setVariable ["bmkhs_autoTaxiPitchFloor", getNumber (_config >> "autoTaxiPitchFloor")];   //deg
private _taxiGains = getArray (_config >> "pidAutoTaxi");
if (count _taxiGains != 4) then {
    if (isClass (_config >> "Wheels")) then {
        "[BMKHS] INPUT CONFIG ERROR: Wheels declared but pidAutoTaxi[] {kp, ki, kd, limit} is missing. Auto taxi does nothing." call bmkhs_fnc_utilConfigError;
    };
    _taxiGains = [0, 0, 0, 0];
};
//Declared per kt of taxi speed error; the loop runs in m/s
_taxiGains params ["_taxiKp", "_taxiKi", "_taxiKd", "_taxiLimit"];
_heli setVariable ["bmkhs_pid_autoTaxi", [_taxiKp * MPS_TO_KNOTS, _taxiKi * MPS_TO_KNOTS, _taxiKd * MPS_TO_KNOTS, _taxiLimit] call bmkhs_fnc_pidCreate];
//Its roll, rolling on the wheels: the roll rate held at zero
_heli setVariable ["bmkhs_autoTaxiRollOut",    0.0];     //its roll cyclic, + left
private _taxiRollGains = getArray (_config >> "pidAutoTaxiRoll");
if (count _taxiRollGains != 4) then {
    if (isClass (_config >> "Wheels")) then {
        "[BMKHS] INPUT CONFIG ERROR: Wheels declared but pidAutoTaxiRoll[] {kp, ki, kd, limit} is missing. Auto taxi does not level the aircraft in a turn." call bmkhs_fnc_utilConfigError;
    };
    _taxiRollGains = [0, 0, 0, 0];
};
_heli setVariable ["bmkhs_pid_autoTaxiRoll", _taxiRollGains call bmkhs_fnc_pidCreate];

//Auto pedal
_heli setVariable ["bmkhs_autoPedalHdg",       getDir _heli];
_heli setVariable ["bmkhs_autoPedalRegime",    "hdg"];   //hdg | ntt | aero | taxi (live regime)
_heli setVariable ["bmkhs_autoPedalPos",       0.0];     //where the feet have the pedals
_heli setVariable ["bmkhs_autoPedalTrim",      0.0];     //the pedal that holds the heading
_heli setVariable ["bmkhs_autoPedalHdgSet",    true];    //heading captured
_heli setVariable ["bmkhs_autoPedalEaseTime",  0.0];     //s since the pedal was released, until it is
_heli setVariable ["bmkhs_autoPedalRawPrev",   0.0];     //pilot's raw pedal, last frame
_heli setVariable ["bmkhs_autoPedalSprung",    false];   //analog pedal springing back - released
_heli setVariable ["bmkhs_autoPedalClimb",     false];   //a pedal held through lift-off, until AUTOTAXI_BLEND_FT
_heli setVariable ["bmkhs_autoPedalKeyTime",   0.0];     //s the pedal has been held
_heli setVariable ["bmkhs_autoPedalTapDeg",    0.0];     //deg tapped, not yet in the heading held, + right
//The collective's pedal: {pedal per unit of collective in the hover, kt it has faded out by, the pedal at flat pitch, + right: 0 left out}. Skids without it is a config error.
private _feedRow = getArray (_config >> "autoPedalCollective");
if !(count _feedRow in [2, 3]) then {
    if (!isClass (_config >> "Wheels")) then {
        "[BMKHS] INPUT CONFIG ERROR: autoPedalCollective[] {pedal per collective, kt} is missing. Auto pedal does not move with the collective, and stays at neutral until the skids are off the ground." call bmkhs_fnc_utilConfigError;
    };
    _feedRow = [0, 0];
};
_heli setVariable ["bmkhs_autoPedalCollective", [_feedRow select 0, (_feedRow select 1) * KNOTS_TO_MPS, _feedRow param [2, 0.0]]];
_heli setVariable ["bmkhs_autoPedalFeed",      nil];     //that pedal last frame, + right; none until the feet have the pedals
_heli setVariable ["bmkhs_autoPedalPath",      nil];     //the slip in trim, deg, kept through a pull or a push; none outside aero
_heli setVariable ["bmkhs_autoPedalTurn",      0.0];     //the way the foot is turning it in the hover: -1 left, 1 right, 0 not
_heli setVariable ["bmkhs_autoPedalOver",      0.0];     //that turn's pedal, from the trim
_heli setVariable ["bmkhs_autoPedalAsk",       0.0];     //the yaw rate it asks for, eased in and out, deg/s, + right
_heli setVariable ["bmkhs_autoPedalYawPrev",   0.0];     //deg/s last frame
_heli setVariable ["bmkhs_autoPedalSlowing",   0.0];     //how fast the yaw is slowing, smoothed, deg/s2
//The rate a held pedal asks for on the wheels. Wheels declared without it is a config error.
if (isClass (_config >> "Wheels") && {!isNumber (_config >> "autoPedalTaxiRate")}) then {
    "[BMKHS] INPUT CONFIG ERROR: Wheels declared but autoPedalTaxiRate is missing. Auto pedal does not turn the aircraft on the wheels." call bmkhs_fnc_utilConfigError;
};
_heli setVariable ["bmkhs_autoPedalTaxiRate",  getNumber (_config >> "autoPedalTaxiRate")];   //deg/s
