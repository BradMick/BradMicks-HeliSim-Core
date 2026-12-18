/* ----------------------------------------------------------------------------
Function: aeroSurface

Description:
    Quads cut into elements for aeroSurfaceGroup: each panel cut along its
    span, each element its point, area, chord, normal, chord length and chord
    line position.

    A surface facing none of the six has no elements, and makes no force.

Parameters:
    surface      - Its panels, each its four corners, model space, m [Array]
    facing       - right, left, forward, backward, up or down [String]
    numElements  - Elements along each panel's span; at least one [Number]
    chordLinePos - Where along the chord the force acts, a fraction back from
                   the leading edge [Number]

Returns:
    The elements [Array of AeroElement]
---------------------------------------------------------------------------- */
#include "functions/aeroSurface/aeroSurface.h"

#include <algorithm>
#include <iterator>

namespace bmkhs {

std::vector<AeroElement> aeroSurface(const std::vector<std::array<Vec3, 4>>& surface, const std::string& facingName,
    double numElements, double chordLinePos) {
    std::vector<AeroElement> elements;

    //Always at least one element
    numElements = std::max(numElements, 1.0);

    static constexpr const char* facings[] = {"right", "left", "forward", "backward", "up", "down"};
    static constexpr Vec3 facingVectors[] = {{1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}};
    const auto faces = std::find(std::begin(facings), std::end(facings), facingName);
    if (faces == std::end(facings)) return elements;
    const Vec3 facing = facingVectors[faces - std::begin(facings)];

    //Quad coords - fm_generateAeroSurfacePoints.py's order, A-B the leading edge
    //  + A-------------+-------------B
    //    |             |             |
    //    F-------------E-------------G
    //    |             |             |
    //  - D-------------+-------------C

    for (const std::array<Vec3, 4>& quad : surface) {
        const Vec3& A_surfaceRootLeadingEdge  = quad[0];
        const Vec3& B_surfaceTipLeadingEdge   = quad[1];
        const Vec3& C_surfaceTipTrailingEdge  = quad[2];
        const Vec3& D_surfaceRootTrailingEdge = quad[3];

        for (int j = 0; j <= numElements - 1; ++j) {
            const Vec3 a = A_surfaceRootLeadingEdge  + ((B_surfaceTipLeadingEdge  - A_surfaceRootLeadingEdge)  * (j / numElements));
            const Vec3 b = A_surfaceRootLeadingEdge  + ((B_surfaceTipLeadingEdge  - A_surfaceRootLeadingEdge)  * ((j + 1) / numElements));
            const Vec3 c = D_surfaceRootTrailingEdge + ((C_surfaceTipTrailingEdge - D_surfaceRootTrailingEdge) * ((j + 1) / numElements));
            const Vec3 d = D_surfaceRootTrailingEdge + ((C_surfaceTipTrailingEdge - D_surfaceRootTrailingEdge) * (j / numElements));

            const Vec3 f = d + ((a - d) * (1.0 - chordLinePos));
            const Vec3 g = c + ((b - c) * (1.0 - chordLinePos));
            const Vec3 e = f + ((g - f) * 0.5);

            const Vec3 chordVec  = (a + ((b - a) * 0.5)) - (d + ((c - d) * 0.5));
            const Vec3 chordLine = vectorNormalized(chordVec);

            Vec3 up = vectorNormalized(vectorCrossProduct(vectorNormalized(g - f), chordLine));
            if (vectorDotProduct(up, facing) < 0.0) up = up * -1.0;

            elements.push_back(AeroElement{e, mathGetArea(a, b, c, d), chordLine, up, vectorMagnitude(chordVec), chordLinePos});
        }
    }

    return elements;
}

}
