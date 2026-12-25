/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllNames

Description:
    The aircraft's variables as Core's DLL lists them, each [name, kind]: 0 only
    Core writes it, 1 a pack may too, 2 a circuit. An answer to the DLL's calls
    names a variable by its place here. The list grows; this gets what is new.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli"];

private _names = _heli getVariable "bmkhs_dllNames";
while {
    (["names", [_heli getVariable "bmkhs_dllId", count _names]] call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
    private _more = if (_ok) then { parseSimpleArray _answer } else { [] };
    _names append _more;
    _more isNotEqualTo []
} do {};