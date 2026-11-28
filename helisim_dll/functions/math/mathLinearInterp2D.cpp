/* ----------------------------------------------------------------------------
Function: mathLinearInterp2D

Description:
    Interpolates a value from a table that varies along TWO axes - a lift
    coefficient that changes with collective and airspeed, a torque curve that
    changes with temperature, and so on.

    Takes a grid already built and validated by mathBuildInterpGrid. The rows
    are read on the row key and the result on the column key, each as
    mathLinearInterp reads a table, so the ends of both axes hold their last
    value. Only the two columns either side of the column key are worked out.

Parameters:
    grid   - From mathBuildInterpGrid [InterpGrid]
    rowKey - Value on the row axis (collective, pedal) [Number]
    colKey - Value on the column axis (airspeed) [Number]

Returns:
    The interpolated value. 0 if the grid is empty [Number]
---------------------------------------------------------------------------- */
#include "functions/math/math.h"

namespace bmkhs {

double mathLinearInterp2D(const InterpGrid& grid, double rowKey, double colKey) {
    const std::vector<std::vector<double>>& rows = grid.rows;
    const std::vector<double>& colKeys = grid.colKeys;
    if (rows.empty()) return 0.0;

    //The first row whose key is above the row key
    std::size_t upper = 0;
    while (upper < rows.size() && !(rows[upper][0] > rowKey)) ++upper;

    //One column's value at the row key
    const auto atRowKey = [&rows, upper, rowKey](std::size_t column) {
        if (upper == 0) return rows[0][column + 1];
        if (upper == rows.size()) return rows[upper - 1][column + 1];
        const std::vector<double>& lowerRow = rows[upper - 1];
        const std::vector<double>& upperRow = rows[upper];
        return lowerRow[column + 1]
            + (upperRow[column + 1] - lowerRow[column + 1]) / (upperRow[0] - lowerRow[0]) * (rowKey - lowerRow[0]);
    };

    //The first column whose key is above the column key
    std::size_t right = 0;
    while (right < colKeys.size() && !(colKeys[right] > colKey)) ++right;
    if (right == 0) return atRowKey(0);
    if (right == colKeys.size()) return atRowKey(right - 1);

    const double lower = atRowKey(right - 1);
    return lower + (atRowKey(right) - lower) / (colKeys[right] - colKeys[right - 1]) * (colKey - colKeys[right - 1]);
}

}
