/* ----------------------------------------------------------------------------
Function: mathBuildInterpGrid

Description:
    Validates a 2D coefficient grid and converts it to the form
    mathLinearInterp2D reads. Called once at init, never per frame.

    The AUTHORED grid is written the way it comes off a spreadsheet. Row 0 is the
    header: its first cell is the STRING naming the column axis, and the rest are
    the column keys. Every row after it starts with its row key and carries one
    value per column.

        {
        //  Coll \ A/S    0.00    10.29    20.58
             {"A/S",      0.00,   10.29,   20.58}
            ,{ 0.00,    0.1000,  0.1000,  0.1000}
            ,{ 0.50,    0.2331,  0.2389,  0.2653}
            ,{ 1.00,    0.4120,  0.4120,  0.4120}
        };

    The header is found BY POSITION and its first cell is never read as a number,
    so no row key can collide with it.

    Every failure is reported once, here, naming the table - a malformed grid
    cannot reach the flight model and read as quietly wrong numbers. The SQF
    writes it to the log; here it is a line in the helicopter's config errors.

Parameters:
    heli - The helicopter, for the error line [Heli]
    arr  - The authored grid, as above [Array]
    name - Table name, used in error messages [String]

Returns:
    The column axis, and the data rows with the header stripped. No rows if
    the grid is invalid [InterpGrid]
---------------------------------------------------------------------------- */
#include "functions/math/math.h"
#include "functions/util/util.h"

#include <cstdio>

namespace bmkhs {

InterpGrid mathBuildInterpGrid(Heli& heli, const ConfigArray& arr, const std::string& name) {
    const auto fail = [&heli, &name](const std::string& reason) {
        utilConfigError(heli, "[BMKHS] " + name + ": " + reason);
        return InterpGrid{};
    };

    if (arr.size() < 2) return fail("needs a header row and at least one data row");

    const ConfigArray* header = std::get_if<ConfigArray>(&arr[0].value);
    if (!header || header->empty() || !std::holds_alternative<std::string>((*header)[0].value)) {
        return fail("row 0 must be the header, first cell a string naming the column axis");
    }

    const std::size_t width = header->size() - 1;
    if (width < 2) return fail("header needs at least two column keys");

    //Column keys ascending - mathLinearInterp walks them in order.
    InterpGrid grid;
    for (std::size_t i = 1; i < header->size(); ++i) {
        const double* key = std::get_if<double>(&(*header)[i].value);
        if (!key || (i > 1 && *key <= grid.colKeys.back())) return fail("column keys must be numbers in ascending order");
        grid.colKeys.push_back(*key);
    }

    //Every row: right width, numeric, row keys ascending.
    std::string err;
    double lastKey = 0;
    for (std::size_t i = 0; i + 1 < arr.size(); ++i) {
        const ConfigArray* row = std::get_if<ConfigArray>(&arr[i + 1].value);
        //As the SQF has it, a row that is not an array is named even after an earlier fault
        if (!row) {
            err = "row " + std::to_string(i) + " is not an array";
            continue;
        }
        if (err.empty() && row->size() != width + 1) {
            err = "row " + std::to_string(i) + " has " + std::to_string(row->size()) + " values, header declares "
                + std::to_string(width) + " columns (+1 row key)";
        }
        std::vector<double> values;
        values.reserve(row->size());
        bool numeric = true;
        for (const ConfigValue& cell : *row) {
            const double* number = std::get_if<double>(&cell.value);
            if (!number) { numeric = false; break; }
            values.push_back(*number);
        }
        if (err.empty() && !numeric) err = "row " + std::to_string(i) + " has a non-numeric value";
        if (err.empty() && i > 0 && values[0] <= lastKey) {
            char key[32];
            std::snprintf(key, sizeof(key), "%g", values[0]);
            err = "row " + std::to_string(i) + " key " + key + " is not above the row above it";
        }
        if (err.empty()) {
            lastKey = values[0];
            grid.rows.push_back(std::move(values));
        }
    }
    if (!err.empty()) return fail(err);

    return grid;
}

}
