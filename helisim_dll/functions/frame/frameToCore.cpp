/* ----------------------------------------------------------------------------
Function: frameToCore

Description:
    A value in a game's axes, turned into Core's. Every value that comes in
    from a game goes through here.

    A rotation is also multiplied by the matrix's determinant: +1 where the
    game's axes are Core's turned about, -1 where they are its mirror image,
    which reverses the sense of every rotation.

Parameters:
    game     - The game the value is from [Game]
    axes     - Whether it is in the aircraft's axes or the world's [Axes]
    quantity - A vector, or a rotation [Quantity]
    value    - The value, in the game's axes [Vec3]

Returns:
    The value in Core's axes [Vec3]
---------------------------------------------------------------------------- */
#include "functions/frame/frame.h"

namespace bmkhs {

Vec3 frameToCore(Game game, Axes axes, Quantity quantity, const Vec3& value) {
    const Matrix3& matrix = frameMatrix(game, axes);
    const Vec3 turned = matrix * value;
    return quantity == Quantity::rotation ? turned * determinant(matrix) : turned;
}

}
