/* ----------------------------------------------------------------------------
Function: aeroSurfaceGroup

Description:
    Elements combined into one: their summed area at their area-weighted
    point, chord and normal, and the set's length along that chord, leading
    edge to trailing edge.

Parameters:
    elements - The elements [Array of AeroElement]

Returns:
    The one element [AeroElement]
---------------------------------------------------------------------------- */
#include "functions/aeroSurface/aeroSurface.h"

#include <algorithm>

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

    //Each element's leading and trailing edge along the set's chord
    double alongMin = 0.0;
    double alongMax = 0.0;
    bool first = true;
    for (const AeroElement& element : elements) {
        const double lead  = vectorDotProduct(chord, element.point + (element.chordLine * (element.chordLength * element.chordLinePos)));
        const double trail = vectorDotProduct(chord, element.point + (element.chordLine * (element.chordLength * (element.chordLinePos - 1.0))));
        if (first) { alongMin = std::min(lead, trail); alongMax = std::max(lead, trail); first = false; }
        alongMin = std::min({alongMin, lead, trail});
        alongMax = std::max({alongMax, lead, trail});
    }

    AeroElement group{point * (1.0 / area), area, chord, up};
    group.length = alongMax - alongMin;
    return group;
}

}
