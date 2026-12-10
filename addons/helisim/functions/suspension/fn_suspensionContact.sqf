/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_suspensionContact

Description:
    One wheel's ground ray: its strut compression, zero at full extension,
    sag where the model draws it.

Parameters:
    _heli  - The helicopter [Object]
    _wheel - The wheel, from bmkhs_wheels [HashMap]

Returns:
    Compression, m, -1 off the ground [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\suspension\suspension.hpp"

params ["_heli", "_wheel"];

private _sag    = _wheel get "sag";
private _bottom = _heli modelToWorldWorld ((_wheel get "position") vectorAdd [0.0, 0.0, -(_wheel get "radius")]);
private _hits   = lineIntersectsSurfaces [
    _bottom vectorAdd [0.0, 0.0, SUSP_RAY_ABOVE],
    _bottom vectorAdd [0.0, 0.0, -_sag],
    _heli, objNull, true, 1, "GEOM"
];

if (_hits isEqualTo []) exitWith { -1.0 };
_sag - ((_bottom select 2) - ((_hits select 0 select 0) select 2))
