/* ----------------------------------------------------------------------------
Function: mathSolveLinear

Description:
    Solves a x = b - as many equations as unknowns - by Gaussian elimination,
    the largest left in each column leading.

Parameters:
    a - The equations' coefficients, a row an equation [Array of rows]
    b - Their right-hand sides [Array]

Returns:
    x, or none when the equations do not fix it
---------------------------------------------------------------------------- */
#include "functions/math/math.h"

namespace bmkhs {

std::optional<std::vector<double>> mathSolveLinear(std::vector<std::vector<double>> a, std::vector<double> b) {
    const std::size_t n = b.size();
    for (std::size_t col = 0; col < n; ++col) {
        std::size_t lead = col;
        for (std::size_t row = col + 1; row < n; ++row) {
            if (std::abs(a[row][col]) > std::abs(a[lead][col])) lead = row;
        }
        if (a[lead][col] == 0.0) return std::nullopt;
        std::swap(a[col], a[lead]);
        std::swap(b[col], b[lead]);
        for (std::size_t row = col + 1; row < n; ++row) {
            const double factor = a[row][col] / a[col][col];
            for (std::size_t k = col; k < n; ++k) a[row][k] -= factor * a[col][k];
            b[row] -= factor * b[col];
        }
    }

    std::vector<double> x(n);
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k) sum -= a[i][k] * x[k];
        x[i] = sum / a[i][i];
    }
    return x;
}

}
