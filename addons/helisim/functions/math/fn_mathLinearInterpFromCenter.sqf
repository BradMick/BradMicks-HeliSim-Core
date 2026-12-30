params ["_inMin", "_inMax", "_input", "_outMin", "_outMid", "_outMax"];

if (_input < 0) then {
    (([[[_inMin, _outMin], [0, _outMid]], _input] call bmkhs_fnc_mathLinearInterp) select 1);
} else {
    (([[[0, _outMid], [_inMax, _outMax]], _input] call bmkhs_fnc_mathLinearInterp) select 1);
};
