/* ----------------------------------------------------------------------------
Function: frameMatrix

Description:
    A game's axes against Core's - the one table every conversion reads.

    Each row is one of Core's axes written in the game's: right, forward, up
    for the aircraft; east, north, up for the world. So the matrix times a
    value in the game's axes is the value in Core's.

    Arma:  Core's axes are Arma's.
    DCS:   x forward, y up, z right for the aircraft; x north, y up, z east
           for the world (Eagle Dynamics, scripting engine "Basic terms and
           types"; the EFM API header for the aircraft's).
    Unity: x right, y up, z forward (Vector3.right, up and forward) - the
           mirror image of Core's. A scene's z is taken as north and its x as
           east.

Parameters:
    game - The game [Game]
    axes - The aircraft's axes or the world's [Axes]

Returns:
    The matrix
---------------------------------------------------------------------------- */
#include "functions/frame/frame.h"

namespace bmkhs {

const Matrix3& frameMatrix(Game game, Axes axes) {
    static constexpr Matrix3 same{{
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    }};
    //Core's right is DCS's z, its forward DCS's x, its up DCS's y - and east, north, up the same
    static constexpr Matrix3 dcs{{
        {0.0, 0.0, 1.0},
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}
    }};
    //Core's right is Unity's x, its forward Unity's z, its up Unity's y
    static constexpr Matrix3 unity{{
        {1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0},
        {0.0, 1.0, 0.0}
    }};

    //By game, then model and world
    static constexpr const Matrix3* table[3][2] = {
        {&same,  &same},
        {&dcs,   &dcs},
        {&unity, &unity}
    };
    return *table[static_cast<int>(game)][static_cast<int>(axes)];
}

}
