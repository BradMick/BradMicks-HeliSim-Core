/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_mathSolveLinear

Description:
    Solves a x = b: Gaussian elimination, the largest pivot first.

Parameters:
    _a - The square matrix, by rows [Array]
    _b - The right hand side [Array]

Returns:
    x, or [] when a has no single solution [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_a", "_b"];

_a = _a apply { +_x };
_b = +_b;
private _n = count _b;

private _solved = true;
for "_col" from 0 to (_n - 1) do {
    private _lead = _col;
    for "_row" from (_col + 1) to (_n - 1) do {
        if (abs ((_a select _row) select _col) > abs ((_a select _lead) select _col)) then { _lead = _row };
    };
    if (((_a select _lead) select _col) == 0) exitWith { _solved = false };

    private _pivot = _a select _lead;
    _a set [_lead, _a select _col];
    _a set [_col, _pivot];
    private _pivotB = _b select _lead;
    _b set [_lead, _b select _col];
    _b set [_col, _pivotB];

    for "_row" from (_col + 1) to (_n - 1) do {
        private _r      = _a select _row;
        private _factor = (_r select _col) / (_pivot select _col);
        for "_k" from _col to (_n - 1) do { _r set [_k, (_r select _k) - _factor * (_pivot select _k)] };
        _b set [_row, (_b select _row) - _factor * (_b select _col)];
    };
};
if (!_solved) exitWith { [] };

private _solution = _b apply { 0.0 };
for "_i" from (_n - 1) to 0 step -1 do {
    private _sum = _b select _i;
    for "_k" from (_i + 1) to (_n - 1) do { _sum = _sum - ((_a select _i) select _k) * (_solution select _k) };
    _solution set [_i, _sum / ((_a select _i) select _i)];
};
_solution
