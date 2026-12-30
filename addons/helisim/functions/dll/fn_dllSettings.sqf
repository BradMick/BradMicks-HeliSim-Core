/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllSettings

Description:
    Sends Core's settings to its DLL, when one has changed since they last went.

Parameters:
    _force - Send them whatever they are [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
params [["_force", false]];

private _settings = [
    bmkhs_helisimEnvironment, bmkhs_windDisabled, bmkhs_cyclicCenterTrimMode, bmkhs_pedalCenterTrimMode,
    bmkhs_springlessCyclic, bmkhs_springlessPedals, bmkhs_keyboardStickyPitch, bmkhs_keyboardStickyRoll,
    bmkhs_keyboardGamepadStickyYaw, bmkhs_autoPedal, bmkhs_mouseSense,
    bmkhs_autoTaxi, [0, (parseNumber bmkhs_testGwtLbs) / KG_TO_LBS] select bmkhs_testGwtEnabled,
    bmkhs_proportionalCollective, bmkhs_rotorModel, bmkhs_liftDifferential
];
if (!_force && {_settings isEqualTo bmkhs_dllSettingsSent}) exitWith {};
bmkhs_dllSettingsSent = _settings;
["settings", [_settings]] call bmkhs_fnc_dllCall;
