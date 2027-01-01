/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputMouseOnCamera

Description:
    Whether the mouse is moving the player's view and not the aircraft: in
    freelook, or in the pilot's fullscreen camera. The only place this is decided.

Parameters:
    None

Returns:
    True when the mouse is on the camera [Bool]

Author:
    BradMick
---------------------------------------------------------------------------- */
freeLook || {cameraView == "GUNNER"}
