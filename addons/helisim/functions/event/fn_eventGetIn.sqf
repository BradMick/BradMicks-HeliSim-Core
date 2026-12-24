params ["_heli", "", "_unit"];

bmkhs_keyboardCollective         = true;
bmkhs_keyboardCollectivePrevious = true;
bmkhs_pitchScheme                = "kb";
bmkhs_rollScheme                 = "kb";
bmkhs_pedalScheme                = "kbGamepad";

//The player getting in restarts the frame clock and holds input for one frame.
if (_unit != player) exitWith {};
//The stick, pedals and lever rest where they were left
if (_heli getVariable ["bmkhs_initialised", false]) then {
    {
        [_heli, _x select 0, _x select 1] call bmkhs_fnc_inputScheme;
    } forEach [["pitch", "kb"], ["roll", "kb"], ["pedal", "kbGamepad"], ["collective", "kb"]];
};
bmkhs_lastFrameGetIn = true;
_heli setVariable ["bmkhs_previousTime", diag_tickTime];
