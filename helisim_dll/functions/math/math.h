#ifndef BMKHS_HELISIM_DLL_MATH_H
#define BMKHS_HELISIM_DLL_MATH_H

#include "functions/config/config.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

namespace bmkhs {

struct Heli;

//Three components. Model space is x right, y forward, z up; world space is x east, y north, z up.
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3& a, double s)      { return {a.x * s, a.y * s, a.z * s}; }

inline double vectorMagnitude(const Vec3& a) { return std::sqrt((a.x * a.x) + (a.y * a.y) + (a.z * a.z)); }
inline double vectorDotProduct(const Vec3& a, const Vec3& b) { return (a.x * b.x) + (a.y * b.y) + (a.z * b.z); }
inline Vec3 vectorCrossProduct(const Vec3& a, const Vec3& b) {
    return {(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
}
//A vector of no length stays one
inline Vec3 vectorNormalized(const Vec3& a) {
    const double magnitude = vectorMagnitude(a);
    return (magnitude == 0.0) ? Vec3{} : a * (1.0 / magnitude);
}
//A vector turned by a unit quaternion - its vector part q and scalar part w: q v q*
inline Vec3 mathQuaternionRotate(const Vec3& v, const Vec3& q, double w) {
    const Vec3 t = vectorCrossProduct(q, v) * 2.0;
    return v + (t * w) + vectorCrossProduct(q, t);
}

//mathGetArea: the area of a four point polygon
inline double mathGetArea(const Vec3& A, const Vec3& B, const Vec3& C, const Vec3& D) {
    const double AB = vectorMagnitude(B - A);
    const double BC = vectorMagnitude(B - C);
    const double CD = vectorMagnitude(C - D);
    const double DA = vectorMagnitude(A - D);
    const double s  = (AB + BC + CD + DA) * 0.5;
    return std::sqrt((s - AB) * (s - BC) * (s - CD) * (s - DA));
}

//Three rows of three. Times a vector, each row gives one component of the answer.
struct Matrix3 {
    double m[3][3];
};

constexpr Vec3 operator*(const Matrix3& a, const Vec3& v) {
    return {
        (a.m[0][0] * v.x) + (a.m[0][1] * v.y) + (a.m[0][2] * v.z),
        (a.m[1][0] * v.x) + (a.m[1][1] * v.y) + (a.m[1][2] * v.z),
        (a.m[2][0] * v.x) + (a.m[2][1] * v.y) + (a.m[2][2] * v.z)
    };
}

constexpr Matrix3 transpose(const Matrix3& a) {
    return {{
        {a.m[0][0], a.m[1][0], a.m[2][0]},
        {a.m[0][1], a.m[1][1], a.m[2][1]},
        {a.m[0][2], a.m[1][2], a.m[2][2]}
    }};
}

constexpr double determinant(const Matrix3& a) {
    return (a.m[0][0] * ((a.m[1][1] * a.m[2][2]) - (a.m[1][2] * a.m[2][1])))
         - (a.m[0][1] * ((a.m[1][0] * a.m[2][2]) - (a.m[1][2] * a.m[2][0])))
         + (a.m[0][2] * ((a.m[1][0] * a.m[2][1]) - (a.m[1][1] * a.m[2][0])));
}

//The SQF's angles are degrees
inline double rad(double degrees) { return degrees * (std::numbers::pi / 180.0); }
inline double deg(double radians) { return radians * (180.0 / std::numbers::pi); }
inline double sinDeg(double degrees)       { return std::sin(rad(degrees)); }
inline double cosDeg(double degrees)       { return std::cos(rad(degrees)); }
inline double asinDeg(double x)            { return deg(std::asin(x)); }
inline double acosDeg(double x)            { return deg(std::acos(x)); }
inline double atan2Deg(double y, double x) { return deg(std::atan2(y, x)); }

//CBA_fnc_simplifyAngle180: the same angle, -180 to 180, deg. As CBA 3.20's fnc_simplifyAngle and
//fnc_simplifyAngle180: to 0..360, then back a turn past 180.
inline double simplifyAngle180(double angle) {
    const double simplified = std::fmod(std::fmod(angle, 360.0) + 360.0, 360.0);
    return (simplified > 180.0) ? simplified - 360.0 : simplified;
}

//Arma's linearConversion: where value is between minFrom and maxFrom, taken to the same place between
//minTo and maxTo. clip holds the answer between those two.
inline double linearConversion(double minFrom, double maxFrom, double value, double minTo, double maxTo, bool clip) {
    const double out = minTo + ((value - minFrom) * (maxTo - minTo) / (maxFrom - minFrom));
    return clip ? std::min(std::max(out, std::min(minTo, maxTo)), std::max(minTo, maxTo)) : out;
}

/* ----------------------------------------------------------------------------
Function: mathLinearInterp

Description:
    Reads a table at a key, between the rows either side of it. A row's first
    entry is its key, and the rows are in ascending order of it. Below the
    first row the answer is the first row; above the last, the last.

Parameters:
    arr - The table [Array of rows]
    key - Where to read it [Number]

Returns:
    The row at the key
---------------------------------------------------------------------------- */
//Rows is any run of equal rows - a fixed table or one read from a pack. A table with no rows gives a row of zeroes.
template <typename Rows>
auto mathLinearInterp(const Rows& arr, double key) {
    using Row = std::remove_cvref_t<decltype(arr[0])>;
    const std::size_t count = arr.size();
    if (count == 0) return Row{};

    std::size_t upper = 0;
    while (upper < count && !(arr[upper][0] > key)) ++upper;
    if (upper == 0) return Row(arr[0]);
    if (upper == count) return Row(arr[count - 1]);

    const Row& lowerRow = arr[upper - 1];
    const Row& upperRow = arr[upper];
    Row out{};
    out[0] = key;
    for (std::size_t i = 1; i < out.size(); ++i) {
        out[i] = lowerRow[i] + (upperRow[i] - lowerRow[i]) / (upperRow[0] - lowerRow[0]) * (key - lowerRow[0]);
    }
    return out;
}

inline bool mathIsNan(double val) { return std::isnan(val); }
inline bool mathIsInf(double val) { return !std::isfinite(val); }

//mathLinearInterpFromCenter: a control either side of its centre, each side to its own end
inline double mathLinearInterpFromCenter(double inMin, double inMax, double input, double outMin, double outMid, double outMax) {
    return (input < 0) ? linearConversion(inMin, 0, input, outMin, outMid, true)
                       : linearConversion(0, inMax, input, outMid, outMax, true);
}

//mathVectorRotate: a vector turned by pitch, roll and yaw, deg
inline Vec3 mathVectorRotate(const Vec3& inVec, double p, double r, double y) {
    const double sinP = sinDeg(p);
    const double sinY = sinDeg(y);
    const double sinR = sinDeg(r);
    const double cosP = cosDeg(p);
    const double cosY = cosDeg(y);
    const double cosR = cosDeg(r);
    const Matrix3 rotMat{{
        { cosR * cosY + sinR * sinP * sinY, -cosR * sinY + sinR * sinP * cosY,  sinR * cosP},
        { cosP * sinY,                       cosP * cosY,                      -sinP       },
        {-sinR * cosY + cosR * sinP * sinY,  sinR * sinY + cosR * sinP * cosY,  cosR * cosP}
    }};
    return rotMat * inVec;
}

//mathVectorRotateAroundAxis: Rodrigues' rotation formula - inVec turned about axis by angle, deg
inline Vec3 mathVectorRotateAroundAxis(const Vec3& inVec, const Vec3& axis, double angle) {
    const double sin = sinDeg(angle);
    const double cos = cosDeg(angle);
    const double dot = vectorDotProduct(inVec, axis);
    const Vec3 cross = vectorCrossProduct(inVec, axis);
    return {
        inVec.x * cos + cross.x * sin + axis.x * dot * (1 - cos),
        inVec.y * cos + cross.y * sin + axis.y * dot * (1 - cos),
        inVec.z * cos + cross.z * sin + axis.z * dot * (1 - cos)
    };
}

//A table that varies along two axes, as mathBuildInterpGrid leaves it: the column axis, and the data
//rows with the header stripped - each its row key, then one value a column. No rows is an invalid grid.
struct InterpGrid {
    std::vector<double> colKeys;
    std::vector<std::vector<double>> rows;
};

InterpGrid mathBuildInterpGrid(Heli& heli, const ConfigArray& arr, const std::string& name);
double mathLinearInterp2D(const InterpGrid& grid, double rowKey, double colKey);
std::optional<std::vector<double>> mathSolveLinear(std::vector<std::vector<double>> a, std::vector<double> b);

}

#endif
