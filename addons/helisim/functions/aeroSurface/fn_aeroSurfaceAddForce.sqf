#include "\bmkhs_helisim\functions\core\core.hpp"

//Lift and drag on each element at its point. Every surface is one element (bmkhs_fnc_aeroSurfaceGroup).
//_downwash is air added to what each element meets, _dynPressureRatio scales its dynamic pressure.
//A coefTable row may carry a fourth number, the moment coefficient CM on the element's area and length,
//+ turning the leading edge the way the surface faces.
params ["_heli", "_label", "_elements", "_coefTable", ["_downwash", [0.0, 0.0, 0.0]], ["_dynPressureRatio", 1.0]];

if (!local _heli) exitWith {};

private _deltaTime      = _heli getVariable "bmkhs_deltaTime";
private _rho            = (_heli getVariable "bmkhs_rho") * _dynPressureRatio;
private _velModelSpace  = _heli getVariable "bmkhs_velModelSpace";
private _angularVel     = _heli getVariable "bmkhs_angVelModelSpace";
private _heliCom        = getCenterOfMass _heli;

private _debugLineScale = 1.0 / 30.0;

{
    _x params ["_e", "_area", "_chordLine", "_up", "_lines", "_length"];

    if (BMKHS_FM_DEBUG) then {
    { [_heli, _x select 0, _x select 1, _x select 2] call bmkhs_fnc_debugDrawLine; } forEach _lines;
    [_heli, _e, _e vectorAdd _chordLine, "blue"]  call bmkhs_fnc_debugDrawLine;
    [_heli, _e, _e vectorAdd _up,        "white"] call bmkhs_fnc_debugDrawLine;
    };

    //Air the element meets: the motion reversed plus w x r (the rates are left-handed), plus the downwash
    private _relativeWind = ((_velModelSpace vectorMultiply -1.0) vectorAdd (_angularVel vectorCrossProduct (_e vectorDiff _heliCom))) vectorAdd _downwash;

    if (BMKHS_FM_DEBUG) then {
    [_heli, _e vectorDiff (vectorNormalized _relativeWind), _e, "red"] call bmkhs_fnc_debugDrawLine;
    };

    //Spanwise air left out
    private _relWindY = _chordLine vectorDotProduct _relativeWind;
    private _relWindZ = _up vectorDotProduct _relativeWind;
    _relativeWind     = (_chordLine vectorMultiply _relWindY) vectorAdd (_up vectorMultiply _relWindZ);

    if (BMKHS_FM_DEBUG) then {
    [_heli, _e vectorDiff (vectorNormalized _relativeWind), _e, "green"] call bmkhs_fnc_debugDrawLine;
    };

    private _relativeWindNormalized = vectorNormalized _relativeWind;
    private _AoA                    = _chordLine vectorDotProduct (_relativeWindNormalized vectorMultiply -1.0);
    _AoA = [_AoA, -1.0, 1.0] call BIS_fnc_clamp;
    _AoA = acos _AoA;

    private _yAxisDotRelativeWind = _up vectorDotProduct _relativeWindNormalized;
    if (_yAxisDotRelativeWind < 0.0) then {
        _AoA = _AoA * -1.0;
    };

    //Lift, drag and moment coefficients - one table read, the row is [AoA, CL, CD] or [AoA, CL, CD, CM]
    ([_coefTable, _AoA] call bmkhs_fnc_mathLinearInterp) params ["", "_CL", "_CD", ["_CM", 0.0]];
    private _v     = (vectorMagnitude _relativeWind) min VEL_VNE;
    private _lift  = _CL * 0.5 * _rho * _area * (_v * _v);
    private _drag  = _CD * 0.5 * _rho * _area * (_v * _v);

    private _liftVector = _relativeWindNormalized vectorCrossProduct _up;
    _liftVector = _liftVector vectorCrossProduct _relativeWindNormalized;
    _liftVector = vectorNormalized _liftVector;
    _liftVector = _liftVector vectorMultiply (_lift * _deltaTime);

    //Drag acts along the relative wind
    private _dragVector = _relativeWindNormalized vectorMultiply (_drag * _deltaTime);

    if (BMKHS_FM_DEBUG) then {
    [_heli, _e vectorAdd (_liftVector vectorMultiply _debugLineScale), _e, "green"] call bmkhs_fnc_debugDrawLine;
    [_heli, _e vectorAdd (_dragVector vectorMultiply _debugLineScale), _e, "red"]   call bmkhs_fnc_debugDrawLine;
    };

    if (BMKHS_FORCES_DEBUG) then {
        private _acc = _heli getVariable "bmkhs_dbgForces";
        _acc pushBack [_label, _liftVector vectorAdd _dragVector, _e vectorDiff _heliCom];
        _heli setVariable ["bmkhs_dbgForces", _acc];
    };

    [_heli, _liftVector, _e] call bmkhs_fnc_utilAddForce;
    [_heli, _dragVector, _e] call bmkhs_fnc_utilAddForce;

    //The surface's own moment - a couple about the chord crossed with the normal, no net force
    if (_CM != 0.0) then {
        private _couple = _up vectorMultiply (_CM * 0.5 * _rho * _area * (_v * _v) * _length * _deltaTime);
        [_heli, _couple, _e vectorAdd _chordLine] call bmkhs_fnc_utilAddForce;
        [_heli, _couple vectorMultiply -1.0, _e] call bmkhs_fnc_utilAddForce;
        if (BMKHS_FORCES_DEBUG) then {
            private _acc = _heli getVariable "bmkhs_dbgForces";
            _acc pushBack [_label, _couple, (_e vectorAdd _chordLine) vectorDiff _heliCom];
            _acc pushBack [_label, _couple vectorMultiply -1.0, _e vectorDiff _heliCom];
            _heli setVariable ["bmkhs_dbgForces", _acc];
        };
    };
} forEach _elements;
