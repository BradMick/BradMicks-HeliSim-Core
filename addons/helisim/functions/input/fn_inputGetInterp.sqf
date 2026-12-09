params ["_currentInput", "_previousInput"];

//The input moves the control from its trim one for one, either way - full input is the trim ± 1.
//Past the stops is allowed: the caller limits it.
_previousInput + _currentInput
