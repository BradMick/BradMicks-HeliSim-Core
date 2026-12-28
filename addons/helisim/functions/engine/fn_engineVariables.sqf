/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineVariables

Description:
    Loads the per-engine configuration and initialises engine state. Core loops
    over numEngines, so an aircraft declares as many engines as it has.

    Each engine becomes one hashmap keyed by the config's own property names, so
    adding a knob to the config means naming it in the field list below and
    nothing else.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_config"];
#include "\bmkhs_helisim\functions\systems\systems.hpp"
#include "\bmkhs_helisim\functions\engine\engine.hpp"

//Fields grouped by the assembly that owns them, matching the config's own nesting. The key a
//reader asks for IS the config property name, so grepping a knob finds config, list and use.
//Every field lands in ONE flat hashmap - the grouping is the config's, not the reader's.
private _numFields = [
     "designRpm"
   , "npFly"
   , "maxFuelFlow"
   , "powerKw"
     //Hard shutdowns - fly weights and the electrical trip.
   , "maxNg"
   , "maxNp"
];
private _sectionFields = [
     ["Compressor",        ["pressureRatio", "massFlow", "inletDiameter", "ramRecovery", "compDrag", "compDragFloor"
                          , "lightOffNg", "selfSustNg", "idleNg", "ngLimitMax", "ngLimitBase", "ngLimitSlope"]]
   , ["Combustor",         ["fuelLhv", "combustorEfficiency", "maxTgt", "maxTgtSe", "startTgt", "startMinTgt"
                          , "residualHeatGain"]]
   , ["CompressorTurbine", ["turbineEfficiency", "spoolInertia"]]
   , ["PowerTurbine",      ["ptEfficiency", "ptInertia", "ptDrag", "ptDragFloor"]]
   , ["Governor",     ["fuelIdle", "fuelFly", "startFuelBase", "ffwdGain", "leverTravelTime", "loadShareGain"]]
];
private _textFields = ["name", "engineType", "damageRole"];

//Hitpoints declare the count when the airframe has them; numEngines is what an aircraft
//declaring none is counted by.
private _numEngines = [_heli, "engines"] call bmkhs_fnc_damageCount;
if (_numEngines == 0) then { _numEngines = getNumber (_config >> "numEngines") };

//Compressor map, the T700-701C - the default for any engine that declares no compressorMap[] of
//its own. Ng / maxNg (corrected), PR / design, flow / design, efficiency, compressor turbine
//expansion as ln(expansion) / ln(design PR).
private _compressorMap =
[
     [0.0000, 0.0588, 0.0000, 0.544, 0.0000]
    ,[0.0500, 0.0595, 0.0116, 0.544, 0.0037]
    ,[0.1000, 0.0618, 0.0329, 0.544, 0.0158]
    ,[0.1500, 0.0656, 0.0604, 0.544, 0.0348]
    ,[0.2000, 0.0712, 0.0930, 0.544, 0.0610]
    ,[0.2500, 0.0789, 0.1300, 0.544, 0.0938]
    ,[0.3000, 0.0891, 0.1709, 0.544, 0.1326]
    ,[0.3500, 0.1024, 0.2153, 0.544, 0.1770]
    ,[0.4000, 0.1194, 0.2631, 0.544, 0.2261]
    ,[0.4500, 0.1410, 0.3139, 0.544, 0.2792]
    ,[0.5000, 0.1683, 0.3676, 0.544, 0.3357]
    ,[0.5500, 0.2026, 0.4241, 0.544, 0.3949]
    ,[0.6000, 0.2456, 0.4833, 0.544, 0.4564]
    ,[0.6173, 0.2629, 0.5043, 0.544, 0.4781]
    ,[0.6768, 0.3329, 0.5891, 0.595, 0.4779]
    ,[0.7546, 0.4559, 0.7130, 0.642, 0.4882]
    ,[0.8125, 0.5971, 0.8152, 0.657, 0.5148]
    ,[0.8369, 0.6835, 0.8609, 0.654, 0.5372]
    ,[0.8592, 0.7712, 0.9043, 0.656, 0.5534]
    ,[0.8712, 0.8288, 0.9283, 0.652, 0.5670]
    ,[0.8772, 0.8571, 0.9413, 0.650, 0.5738]
    ,[0.9167, 1.0306, 1.0196, 0.653, 0.5938]
    ,[0.9500, 1.1766, 1.0855, 0.656, 0.6040]
    ,[1.0000, 1.3959, 1.1845, 0.659, 0.6112]
];

private _engines = [];

for "_i" from 1 to _numEngines do {
    private _e = (_config >> "Engines") >> format ["Engine%1%2", ["0", ""] select (_i > 9), _i];

    //Hashmap, not a positional array: adding or removing a field cannot silently shift
    //what every reader sees.
    private _engine = createHashMap;

    { _engine set [_x, getNumber (_e >> _x)]; } forEach _numFields;
    { _engine set [_x, getText   (_e >> _x)]; } forEach _textFields;

    {
        _x params ["_section", "_fields"];
        private _sect = _e >> _section;
        { _engine set [_x, getNumber (_sect >> _x)]; } forEach _fields;
    } forEach _sectionFields;

    _engine set ["pid", getArray (_e >> "Governor" >> "pid")];

    //Ng fly-weight trip - maxNg unless declared; 0 for an engine without fly weights.
    _engine set ["ngOvrspdProt", [_engine get "maxNg", getNumber (_e >> "ngOvrspdProt")] select (isNumber (_e >> "ngOvrspdProt"))];
    //Np electrical overspeed trip - npOvrspdProt, or the older maxNp; 0 for none.
    _engine set ["npOvrspdProt", [_engine get "maxNp", getNumber (_e >> "npOvrspdProt")] select (isNumber (_e >> "npOvrspdProt"))];

    _engine set ["damageRoleIndex", getNumber (_e >> "damageRoleIndex")];

    private _name = _engine get "name";
    if (_name isEqualTo "") then { _name = format ["eng %1", _i]; _engine set ["name", _name]; };

    //Starter - air or electric, and what it needs available before the spool will turn.
    private _s = _e >> "Starter";
    _engine set ["starterType",   toLower getText (_s >> "type")];
    _engine set ["starterTorque", getNumber (_s >> "torque")];
    _engine set ["motoringNg",    getNumber (_s >> "motoringNg")];
    _engine set ["starterGates",  (getArray (_s >> "gate")) apply {_x}];

    //What the ECU needs to keep metering fuel. Declaring none means always powered.
    _engine set ["governorGates", (getArray (_e >> "Governor" >> "gate")) apply {_x}];

    _engine set ["ngMin", getNumber (_e >> "ngMin")];
    //Book limits. Oil {minimum, maximum}; the rest low to high {limit, seconds, divisor}.
    { _engine set [_x, getArray (_e >> _x)]; }
        forEach ["oilPsiLimits", "ngLimits", "npLimits", "tqLimits", "tgtLimits", "tqLimitsSe", "tgtLimitsSe"];

    //refTq is derived, never declared: Q = P / w from maximum continuous power at governed Np.
    _engine set ["refTq", ((_engine get "powerKw") * 1000)
                        / ((_engine get "designRpm") * (_engine get "npFly") * 0.10472)];

    //The engine's own map if it declares one, Core's T700-701C if not.
    private _map = getArray (_e >> "Compressor" >> "compressorMap");
    if (_map isEqualTo []) then { _map = _compressorMap };
    _engine set ["compressorMap", _map];
    //Airflow trim by FAT, {FAT, multiplier} - the one table that dials the engine onto its charts.
    _engine set ["airflowTable", getArray (_e >> "Compressor" >> "airflowTable")];

    //The spool's torque scale: compressor power at Ng 1.0 on a standard day, untrimmed.
    ([_map, 1.0 / (_engine get "maxNg")] call bmkhs_fnc_mathLinearInterp)
        params ["", "_prFrac", "_flowFrac", "_eff"];
    private _pr = (_engine get "pressureRatio") * _prFrac;
    private _t3 = GT_STD_TEMP_K * (1 + (((_pr ^ ((GT_GAMMA_COLD - 1) / GT_GAMMA_COLD)) - 1) / _eff));
    _engine set ["spoolUnitKw", (_engine get "massFlow") * _flowFrac * GT_CP_COLD * (_t3 - GT_STD_TEMP_K)
                                / GT_SPOOL_UNIT_LOAD];

    //The starter gives its full torque until its power limit takes over, then power / Ng - it keeps
    //pushing, ever less, until selfSustNg. The power limit is solved so that power / Ng balances the
    //unfired spool's torque - the compressor net of what its turbine recovers - at motoringNg on a
    //standard day: where a crank with no fuel settles.
    private _motoringNg = (_engine get "motoringNg") max GT_NG_TORQUE_FLOOR;
    ([_engine, _motoringNg, 15, GT_STD_PRESSURE_KPA, 0] call bmkhs_fnc_gasTurbineCompressor)
        params ["", "", "_mDotM", "_t3M", "", "_compPowerM", "_ctExpansionM"];
    private _xh       = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;
    private _ctPowerM = (_mDotM max 0.001) * GT_CP_HOT * (_engine get "turbineEfficiency") * _t3M
                      * (1 - (_ctExpansionM ^ (-_xh)));
    _engine set ["starterPower", (_compPowerM - _ctPowerM) / (_engine get "spoolUnitKw")];

    _engines pushBack _engine;
};

_heli setVariable ["bmkhs_numEngines", _numEngines];
_heli setVariable ["bmkhs_engines",    _engines];

private _zeros = _engines apply {0.0};

if !(_heli getVariable ["bmkhs_engineInitialised", false]) then {
    [_heli, "bmkhs_engineInitialised", true, true] call bmkhs_fnc_utilSeed;

    //Everything starts OFF, with or without modelled systems. Without them there is no
    //start PROCEDURE - no battery, APU or generators to sequence - but Arma's own startup
    //still runs, and driving it from OFF is what spins the rotor up over that window.
    //The graph then follows: Nr turns the transmission, which drives the accessories,
    //which build pressure. Seeding it already-running skipped all of that and left the
    //values reading as failures until the model caught up.
    //Cold and dark either way: the levers start OFF. With no systems the controller moves
    //them to FLY when the player wakes the aircraft, through the same path a click takes
    //so the animation travels rather than snapping.
    [_heli, "bmkhs_engPowerLeverState", _engines apply {"OFF"}, true] call bmkhs_fnc_utilSeed; //OFF, IDLE, FLY
    [_heli, "bmkhs_engState",           _engines apply {"OFF"}, true] call bmkhs_fnc_utilSeed; //OFF, STARTING, ON
    //The engine switch is read once, on the owner's first frame: on then, the aircraft was placed running.
    [_heli, "bmkhs_engFirstFrame",      true, true] call bmkhs_fnc_utilSeed;
};

if(isMultiplayer) then {
    _heli setVariable ["bmkhs_lastTimePropagated", 0];
};

//The shaft reference the transmission and Nr read.
if (_numEngines > 0) then {
    _heli setVariable ["bmkhs_engDesignRpm", (_engines # 0) get "designRpm"];
};

//Governor PID - one per engine, from that engine's own gains.
_heli setVariable ["bmkhs_pid_engine", _engines apply {(_x get "pid") call bmkhs_fnc_pidCreate}];

//RUNTIME STATE - what the model carries frame to frame.
_heli setVariable ["bmkhs_shiftLocked",           false];
_heli setVariable ["bmkhs_rtrLockDmg",            0.0];     //the main rotor's own damage while the lock has its hitpoint
_heli setVariable ["bmkhs_isSingleEng",           false];

//Latched by either hard trip, cleared by a repair. Seeded here rather than in
//systemsVariables, which runs before the engine count is known.
[_heli, "bmkhs_engineOverspeed",  _engines apply {false}, true] call bmkhs_fnc_utilSeed;

//Damage ladder latches - cleared by a repair.
[_heli, "bmkhs_engChips",         _engines apply {false}, true] call bmkhs_fnc_utilSeed;
[_heli, "bmkhs_engFailed",        _engines apply {false}, true] call bmkhs_fnc_utilSeed;
[_heli, "bmkhs_lowOilPsiFailure", _engines apply {false}, true] call bmkhs_fnc_utilSeed;
_heli setVariable ["bmkhs_engOilHealth",          _engines apply {1.0}];
//Oil below its minimum, running with the lever out of OFF - latched, cleared by a repair.
[_heli, "bmkhs_engOilPsiLow",     _engines apply {false}, true] call bmkhs_fnc_utilSeed;
//Seconds left in the current band, {np, ng, tgt}: -1 none, 0 damage running.
_heli setVariable ["bmkhs_engLimitTimers",        _engines apply {[-1, -1, -1]}];
//The same for the drivetrain the engine's torque loads.
_heli setVariable ["bmkhs_engTqTimer",            _engines apply {-1}];
//useSystems = 0: the engine given the 0.25 fault, -1 until one is.
_heli setVariable ["bmkhs_engFailureResult",      -1];
//Clutch slip - the fraction of torque passed (1 is sound), and each engine's slip clock.
_heli setVariable ["bmkhs_engClutchSlip",         _engines apply {1.0}];
_heli setVariable ["bmkhs_engSlipT",              _engines apply {-1}];
//A random start, so the engines slip out of step.
_heli setVariable ["bmkhs_engSlipWait",           _engines apply {random SYS_SLIP_WAIT_LOW_DMG}];
_heli setVariable ["bmkhs_engSlipDepth",          _engines apply {0}];
//useSystems = 0: when Ng reached idle, -1 until it has.
_heli setVariable ["bmkhs_engIdleSince",          _engines apply {-1}];
//Fuel at the pump, and when its tank ran dry, -1 while it has fuel.
_heli setVariable ["bmkhs_engFuelAvail",          _engines apply {true}];
_heli setVariable ["bmkhs_engStarvedSince",       _engines apply {-1}];

//Outputs
_heli setVariable ["bmkhs_engFuelFlow",                 +_zeros];
_heli setVariable ["bmkhs_engPctNg",              +_zeros];
//Np is state with its own torque balance, not read off the rotor.
_heli setVariable ["bmkhs_engNp",                 +_zeros];
_heli setVariable ["bmkhs_engPctNp",              +_zeros];
//The freewheel - true while the turbine is driving the rotor.
_heli setVariable ["bmkhs_engClutch",             _engines apply {false}];
//How much of the time it has been gripping, 0 to 1 - what the torque gauge is scaled by.
_heli setVariable ["bmkhs_engFreewheelGrip",      +_zeros];
_heli setVariable ["bmkhs_engPctTq",              +_zeros];
//TGT is state, so it starts at ambient.
_heli setVariable ["bmkhs_engTgt",                _engines apply {_heli getVariable "bmkhs_fat"}];
_heli setVariable ["bmkhs_engOilPsi",             +_zeros];
_heli setVariable ["bmkhs_engOutputTq",           +_zeros];
//Latched on the OFF -> IDLE/FLY transition; 1.0 is a purged hot section.
_heli setVariable ["bmkhs_engResidualHeat",       _engines apply {1.0}];
_heli setVariable ["bmkhs_engPrevLever",          _engines apply {"OFF"}];
//The lever's tracked position, as a fuel schedule. Travels up, snaps down.
_heli setVariable ["bmkhs_engLeverSched",         +_zeros];
//Np when the governor took over at FLY; negative until it does.
_heli setVariable ["bmkhs_engNpRef",              _engines apply {-1.0}];
//Fuel the TGT and Ng limiters allow; wide open until one is near its limit.
_heli setVariable ["bmkhs_engLimFuel",            _engines apply {_x get "fuelFly"}];
_heli setVariable ["bmkhs_engNgPrev",             _engines apply {0.0}];
_heli setVariable ["bmkhs_engNgRate",             _engines apply {0.0}];
//Minimum flow that holds Ng at idle; zero until Ng falls under it.
_heli setVariable ["bmkhs_engMinFuel",            +_zeros];
