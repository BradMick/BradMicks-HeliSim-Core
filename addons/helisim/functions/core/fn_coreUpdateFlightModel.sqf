#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli"];

if (bmkhs_rotorModel == 1) then {
    [_heli] call bmkhs_fnc_rotorUpdate;
} else {
    [_heli] call bmkhs_fnc_simpleRotorUpdate;
};
private _rotorsDone = diag_tickTime;

//Fuselage
[_heli] call bmkhs_fnc_fuselageUpdate;

//Wings
[_heli] call bmkhs_fnc_wingUpdate;

//When the rotors were done, for the flight log's cost columns
_rotorsDone
