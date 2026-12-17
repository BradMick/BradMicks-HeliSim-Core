/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_turboShaftEngineSteadyState

Description:
    Where bmkhs_fnc_turboShaftEngine settles at a torque, in the aircraft's air
    and at governed Np. The Ng that makes the torque is found by halving between
    idle and the Ng limiter; a torque outside that gets the nearer end. At each
    Ng the gas is as hot as it takes for the compressor turbine to match the
    compressor, which is what steady means.

Parameters:
    _heli   - The helicopter [Object]
    _engine - That engine's config [HashMap]
    _torque - The torque to make, as a fraction of its 100% torque [Number]

Returns:
    [_ng, _tgt, _fuel, _share] - Ng, TGT deg C, fuel normalised, and the torque it makes as a
    fraction of its 100% torque [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\engine\engine.hpp"

params ["_heli", "_engine", "_torque"];

private _fat  = _heli getVariable "bmkhs_fat";
//kPa, as fn_turboShaftEngine takes it
private _p2   = (_heli getVariable "bmkhs_pressure") * 0.1;
private _velY = (_heli getVariable "bmkhs_velModelSpace") select 1;
private _xh   = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;

//Steady at an Ng: [TGT, fuel, torque]
private _steadyAt = {
    params ["_ng"];
    ([_engine, _ng, _fat, _p2, _velY] call bmkhs_fnc_gasTurbineCompressor)
        params ["", "", "_mDot", "_t3", "_p3", "_compPower", "_ctExpansion"];
    private _heatFlow = (_mDot max 0.001) * GT_CP_HOT;
    private _t4  = _compPower / (_heatFlow * (_engine get "turbineEfficiency") * (1 - (_ctExpansion ^ (-_xh))));
    private _t45 = _t4 - (_compPower / _heatFlow);
    private _shaftTq = ([_engine, _t45, _p3 / _ctExpansion, _p2, _mDot, true, 1.0, 1.0, 0.0]
        call bmkhs_fnc_turboShaftPowerTurbine) select 0;
    [
        _t45 - DEG_C_TO_KELVIN,
        (_t4 - _t3) * _heatFlow / ((_engine get "fuelLhv") * (_engine get "combustorEfficiency") * (_engine get "maxFuelFlow")),
        _shaftTq / (_engine get "refTq")
    ]
};

private _low  = _engine get "idleNg";
private _high = ((_engine get "ngLimitMax") min ((_engine get "ngLimitBase") + ((_engine get "ngLimitSlope") * _fat))) max _low;
for "_i" from 1 to GT_SEED_BISECTIONS do {
    private _mid = 0.5 * (_low + _high);
    if ((([_mid] call _steadyAt) select 2) > _torque) then { _high = _mid } else { _low = _mid };
};

private _ng = 0.5 * (_low + _high);
([_ng] call _steadyAt) params ["_tgt", "_fuel", "_share"];
[_ng, _tgt, _fuel, _share]
