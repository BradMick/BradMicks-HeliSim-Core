/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllCall

Description:
    Asks Core's DLL for something, but for the frame itself (bmkhs_fnc_dllUpdate).
    What went wrong goes to the RPT.

Parameters:
    _function - What is asked [String]
    _args     - Its arguments [Array]

Returns:
    [it worked, the answer or what is wrong] [Array]
---------------------------------------------------------------------------- */
params ["_function", ["_args", []]];

("bmkhs_helisim_core" callExtension [_function, _args]) params ["_answer", "_code", "_error"];
if (_error == 0 && {_code == 0}) exitWith { [true, _answer] };

private _why = switch (_error) do {
    case 0:   { _answer };
    case 403: { "BattlEye blocked the DLL. Start Arma with BattlEye off." };
    case 404: { "bmkhs_helisim_core_x64.dll is not in Core's mod folder." };
    default   { format ["Arma's error %1.", _error] };
};
diag_log text format ["[BMKHS] DLL %1: %2", _function, _why];
[false, _why]
