/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllConfigText

Description:
    A class of the game's config written out as a pack writes it, everything it
    inherits in it, for Core's DLL to read.

Parameters:
    _class - The class [Config]

Returns:
    Its text [String]
---------------------------------------------------------------------------- */
params ["_class"];

//An array as a config has it
private _array = { "{" + ((_this apply { if (_x isEqualType []) then { _x call _array } else { str _x } }) joinString ",") + "}" };

private _seen  = [];
private _parts = [];
{
    private _name = configName _x;
    if (toLower _name in _seen) then { continue };
    _seen pushBack toLower _name;
    _parts pushBack (switch (true) do {
        case (isClass _x):  { format ["class %1 {%2};", _name, [_x] call bmkhs_fnc_dllConfigText] };
        case (isArray _x):  { _name + "[]=" + ((getArray _x) call _array) + ";" };
        case (isNumber _x): { _name + "=" + str getNumber _x + ";" };
        default             { _name + "=" + str getText _x + ";" };
    });
} forEach configProperties [_class, "true", true];

_parts joinString endl
