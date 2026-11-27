#ifndef BMKHS_HELISIM_DLL_MATH_H
#define BMKHS_HELISIM_DLL_MATH_H

#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace bmkhs {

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
inline double atan2Deg(double y, double x) { return deg(std::atan2(y, x)); }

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
template <std::size_t N, std::size_t M>
std::array<double, N> mathLinearInterp(const std::array<std::array<double, N>, M>& arr, double key) {
    std::size_t upper = 0;
    while (upper < M && !(arr[upper][0] > key)) ++upper;
    if (upper == 0) return arr[0];
    if (upper == M) return arr[M - 1];

    const std::array<double, N>& lowerRow = arr[upper - 1];
    const std::array<double, N>& upperRow = arr[upper];
    std::array<double, N> out{};
    out[0] = key;
    for (std::size_t i = 1; i < N; ++i) {
        out[i] = lowerRow[i] + (upperRow[i] - lowerRow[i]) / (upperRow[0] - lowerRow[0]) * (key - lowerRow[0]);
    }
    return out;
}

}

#endif
