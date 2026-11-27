/* ----------------------------------------------------------------------------
Function: frameFromCore

Description:
    A value in Core's axes, turned into a game's. Every force and moment that
    goes back out to a game goes through here. frameToCore, turned round: the
    matrix's transpose undoes it.

Parameters:
    game     - The game the value is for [Game]
    axes     - Whether it is wanted in the aircraft's axes or the world's [Axes]
    quantity - A vector, or a rotation [Quantity]
    value    - The value, in Core's axes [Vec3]

Returns:
    The value in the game's axes [Vec3]
---------------------------------------------------------------------------- */
#include "functions/frame/frame.h"

namespace bmkhs {

Vec3 frameFromCore(Game game, Axes axes, Quantity quantity, const Vec3& value) {
    const Matrix3& matrix = frameMatrix(game, axes);
    const Vec3 turned = transpose(matrix) * value;
    return quantity == Quantity::rotation ? turned * determinant(matrix) : turned;
}

}
