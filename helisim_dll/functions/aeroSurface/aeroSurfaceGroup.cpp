/* ----------------------------------------------------------------------------
Function: aeroSurfaceGroup

Description:
    Elements combined into one: their summed area at their area-weighted
    point, chord and normal.

Parameters:
    elements - The elements [Array of AeroElement]

Returns:
    The one element [AeroElement]
---------------------------------------------------------------------------- */
#include "functions/aeroSurface/aeroSurface.h"

namespace bmkhs {

AeroElement aeroSurfaceGroup(const std::vector<AeroElement>& elements) {
    double area = 0.0;
    Vec3 point;
    Vec3 chord;
    Vec3 up;

    for (const AeroElement& element : elements) {
        area  = area + element.area;
        point = point + (element.point * element.area);
        chord = chord + (element.chordLine * element.area);
        up    = up + (element.up * element.area);
    }

    up = vectorNormalized(up);

    //Chord square to the normal
    chord = vectorNormalized(chord - (up * vectorDotProduct(chord, up)));

    return AeroElement{point * (1.0 / area), area, chord, up};
}

}
