/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_mathLinearInterp

Description:
    Performs linear interpolation given a 2d array of values.

    Each element in the array _arr is a "row" of values, upon which the first
    index is the one that we should match up with x. There can be unlimited
    values in those arrays, as long as they are all of equal length.

    Each value's index must be in ascending order.

Parameters:
    _arr - the aforementioned array
    _key - the value that should be interpolated
    _segment - optional, an empty array: filled with the keys of the two rows _key is between, then how
               fast each value after the key changes with it there. Inside those keys value + slope is
               the table's own answer

Returns:
    Array of results

Examples:
    --- Code
    _interpArray = [[0, -1, 4, 5],
                    [2, -2, 6, 7],
                    [6, -5, 0, 14]]

    _badInterpArray = [[0, -1, 4, 5],
                       [6, -5, 0, 14],
                       [2, -2, 6, 7]]
    //BAD, indexes are out of order

    _result = [_interpArray, 1] call bmkhs_fnc_mathLinearInterp
    //_result => [1, -1.5, 5, 6]

    _result = [_interpArray, -2] call bmkhs_fnc_mathLinearInterp //Below range
    //_result => [0, -1, 4, 5]

    _result = [_interpArray, 10] call bmkhs_fnc_mathLinearInterp //Above range
    //_result => [2, -2, 6, 7]
    ---

Author:
    mattysmith22
---------------------------------------------------------------------------- */
params["_arr", "_key", "_segment"];

private _upperIndex = _arr findIf {
    _x select 0 > _key
}; //Find the index of the value above key

if (_upperIndex == 0) exitWith {
    if (!isNil "_segment") then { _segment append [-1e30, _arr select 0 select 0]; _segment resize [count (_arr select 0) + 1, 0.0] };
    _arr select 0;
}; //If it is below the values that can be interpolated

if (_upperIndex == -1) exitWith {
    if (!isNil "_segment") then { _segment append [_arr select -1 select 0, 1e30]; _segment resize [count (_arr select 0) + 1, 0.0] };
    _arr select -1;
}; //If it is below the values that can be interpolated

private _lowerIndex = _upperIndex - 1;

private _lowerRow = (_arr select _lowerIndex);
private _upperRow = (_arr select _upperIndex);

private _lerp = {
    params["_lowKey", "_highKey", "_lowVal", "_highVal", "_intendedKey"];
    _lowVal + (_highVal - _lowVal) / (_highKey - _lowKey) * (_intendedKey - _lowKey);
};

private _out = [_key];
for "_i" from 1 to (count _lowerRow - 1) do {
    private _interpValue = [_lowerRow select 0, _upperRow select 0, _lowerRow select _i, _upperRow select _i, _key] call _lerp;
    _out pushBack _interpValue;
};
if (!isNil "_segment") then {
    _segment append [_lowerRow select 0, _upperRow select 0];
    private _span = (_upperRow select 0) - (_lowerRow select 0);
    for "_i" from 1 to (count _lowerRow - 1) do { _segment pushBack (((_upperRow select _i) - (_lowerRow select _i)) / _span) };
};
_out;
