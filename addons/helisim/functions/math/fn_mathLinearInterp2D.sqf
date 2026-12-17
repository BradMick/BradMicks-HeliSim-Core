/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_mathLinearInterp2D

Description:
    Interpolates a value from a table that varies along TWO axes - a lift
    coefficient that changes with collective and airspeed, a torque curve that
    changes with temperature, and so on.

    Takes a grid already built and validated by bmkhs_fnc_mathBuildInterpGrid:
    the column axis and the data rows, header stripped. Authoring, validation
    and error reporting all live there; this does nothing but interpolate.

    Only the two columns and the two rows either side of the keys are worked out,
    not the whole table. Past either end of an axis the end value holds, as in
    bmkhs_fnc_mathLinearInterp.

Parameters:
    _grid   - [_colKeys, _rows] from bmkhs_fnc_mathBuildInterpGrid
    _rowKey - value on the row axis (collective, pedal)
    _colKey - value on the column axis (airspeed)

Returns:
    Number - the interpolated value. 0 if the grid is empty.

Examples:
    private _cl = [_liftCoefGrid, _collective, _velXY] call bmkhs_fnc_mathLinearInterp2D;

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_grid", "_rowKey", "_colKey"];

if (_grid isEqualTo []) exitWith {0};

_grid params ["_colKeys", "_rows"];

//The columns either side of the key, the end one past either end
private _hi = _colKeys findIf {_x > _colKey};
private _lo = (_hi - 1) max 0;
if (_hi < 0) then { _hi = (count _colKeys) - 1; _lo = _hi };
private _colShare = if (_hi == _lo) then { 0.0 } else {
    (_colKey - (_colKeys select _lo)) / ((_colKeys select _hi) - (_colKeys select _lo))
};

//A row's value at the column key
private _valueAt = {
    private _low = _this select (_lo + 1);
    _low + (((_this select (_hi + 1)) - _low) * _colShare)
};

//The rows either side of the key, the end one past either end
private _upper = _rows findIf {(_x select 0) > _rowKey};
if (_upper == 0) exitWith { (_rows select 0) call _valueAt };
if (_upper < 0)  exitWith { (_rows select -1) call _valueAt };

private _lowRow  = _rows select (_upper - 1);
private _highRow = _rows select _upper;
private _low     = _lowRow call _valueAt;
_low + (((_highRow call _valueAt) - _low) * ((_rowKey - (_lowRow select 0)) / ((_highRow select 0) - (_lowRow select 0))))
