#include "\bmkhs_helisim\functions\systems\systems.hpp"

params ["_heli", "_wingIndex", "_wing"];

if (!local _heli) exitWith {};

//Keys are the config's own property names - see helisim_wings.hpp.
private _elements       = _wing get "elements";
private _isStab         = (_wing get "name") == "stabilator";

private _cfg           = configOf _heli;
private _sfmPlusConfig = _cfg >> "BMKHS_HeliSim";

private _deltaTime      = _heli getVariable "bmkhs_deltaTime";

if (_isStab) then {
    private _stabDamage = [_heli, "stabilator"] call bmkhs_fnc_damageGet;
    private _dcBusOn    = _heli getVariable ["bmkhs_dcBusOn", true];

    private _stabOutputTable = [[]];
    private _desiredTheta    = 0.0;
    private _theta           = _heli getVariable "bmkhs_stabilatorPosition";

    private _intStabTable = [getArray (_sfmPlusConfig >> "heliSimStabTable"), (_heli getVariable "bmkhs_collectiveOutput")] call bmkhs_fnc_mathLinearInterp;
    _stabOutputTable = [
                        [15.43, _intStabTable select 1]   //30kts
                       ,[20.58, _intStabTable select 2]   //40kts
                       ,[25.72, _intStabTable select 3]   //50kts
                       ,[29.58, _intStabTable select 4]   //57.5kts
                       ,[41.16, _intStabTable select 5]   //80kts
                       ,[42.44, _intStabTable select 6]   //82.5kts
                       ,[51.44, _intStabTable select 7]   //100kts
                       ,[59.16, _intStabTable select 8]   //115kts
                       ,[61.73, _intStabTable select 9]   //120kts
                       ,[72.02, _intStabTable select 10]  //140kts
                       ,[77.17, _intStabTable select 11]  //150kts
                       ,[82.31, _intStabTable select 12]  //160kts
                       ,[84.88, _intStabTable select 13]  //165kts
                       ,[92.60, _intStabTable select 14]  //180kts
                       ];

    if (_stabDamage < SYS_STAB_DMG_THRESH && _dcBusOn) then {
        _desiredTheta = [_stabOutputTable, _heli getVariable "bmkhs_vel2D"] call bmkhs_fnc_mathLinearInterp select 1;
        _theta        = [_theta, _desiredTheta, (1.0 / 1.5) * _deltaTime] call BIS_fnc_lerp;
        _heli setVariable ["bmkhs_stabilatorPosition", _theta];
    };

    _heli animate ["Hstab", _theta];

    private _panels = (_wing get "panels") apply {
        _x params ["_a_wingRootLeadingEdge", "_b_wingTipLeadingEdge", "_c_wingTipTrailingEdge", "_d_wingRootTrailingEdge"];

        private _vectorRight = [1.0, 0.0, 0.0];

        // Trailing edges rotate about the leading edge
        private _stabRoot       = _a_wingRootLeadingEdge vectorDiff _d_wingRootTrailingEdge;
        _stabRoot               = [_stabRoot, _vectorRight, _theta] call bmkhs_fnc_mathVectorRotateAroundAxis;
        _d_wingRootTrailingEdge = _a_wingRootLeadingEdge vectorDiff _stabRoot;

        private _stabTip        = _b_wingTipLeadingEdge vectorDiff _c_wingTipTrailingEdge;
        _stabTip                = [_stabTip, _vectorRight, _theta] call bmkhs_fnc_mathVectorRotateAroundAxis;
        _c_wingTipTrailingEdge  = _b_wingTipLeadingEdge vectorDiff _stabTip;

        [_a_wingRootLeadingEdge, _b_wingTipLeadingEdge, _c_wingTipTrailingEdge, _d_wingRootTrailingEdge]
    };

    //It moves, so it is cut and grouped every frame
    _elements = [[[_panels, _wing get "facing", _wing get "numElements", _wing get "chordLinePos"] call bmkhs_fnc_aeroSurface] call bmkhs_fnc_aeroSurfaceGroup];
};

//Rotor downwash at the surface, by airspeed - straight down. None where the surface declares no table
private _downwash      = [0.0, 0.0, 0.0];
private _downwashTable = _wing get "downwashTable";
if (_downwashTable isNotEqualTo []) then {
    _downwash = [0.0, 0.0, -(([_downwashTable, _heli getVariable "bmkhs_vel2D"] call bmkhs_fnc_mathLinearInterp) select 1)];
};

[_heli, format ["wing %1", _wingIndex], _elements, _wing get "airfoilTable", _downwash, _wing get "dynPressureRatio"] call bmkhs_fnc_aeroSurfaceAddForce;
