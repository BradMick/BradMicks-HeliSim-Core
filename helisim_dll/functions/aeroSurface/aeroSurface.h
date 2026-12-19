#ifndef BMKHS_HELISIM_DLL_AERO_SURFACE_H
#define BMKHS_HELISIM_DLL_AERO_SURFACE_H

#include "functions/math/math.h"

#include <array>
#include <span>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//One element of a surface - a strip of it, or the whole surface grouped into one
struct AeroElement {
    Vec3 point;                 //where its force acts, model space, m
    double area = 0.0;          //m2
    Vec3 chordLine;             //along its chord, toward the leading edge
    Vec3 up;                    //its normal, the way the surface faces
    double chordLength = 0.0;   //m, leading edge to trailing edge
    double chordLinePos = 0.0;  //chord fraction back from the leading edge the force acts at
    double length = 0.0;        //m, a grouped set's length along its chord (aeroSurfaceGroup)
};

std::vector<AeroElement> aeroSurface(const std::vector<std::array<Vec3, 4>>& surface, const std::string& facing,
    double numElements, double chordLinePos);
AeroElement aeroSurfaceGroup(const std::vector<AeroElement>& elements);
void aeroSurfaceAddForce(Heli& heli, const std::string& label, std::span<const AeroElement> elements,
    std::span<const std::array<double, 4>> coefTable, const Vec3& downwash = {}, double dynPressureRatio = 1.0);

}

#endif
