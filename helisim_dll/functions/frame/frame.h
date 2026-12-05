#ifndef BMKHS_HELISIM_DLL_FRAME_H
#define BMKHS_HELISIM_DLL_FRAME_H

#include "functions/math/math.h"

namespace bmkhs {

struct Heli;

/* ----------------------------------------------------------------------------
The one place axes are converted.

Core's axes are the model's own and do not change: the aircraft's are x right,
y forward, z up; the world's are x east, y north, z up. Every game has
different ones. frameMatrix holds each game's against Core's, and frameToCore
and frameFromCore apply it. Nothing else in the DLL converts an axis, and a
pack never does.
---------------------------------------------------------------------------- */

//The games the DLL is entered from
enum class Game { arma, dcs, unity };

//Which of a game's sets of axes a value is in: the aircraft's own, or the world's
enum class Axes { model, world };

//What kind of value it is. A vector is a position, velocity or force. A rotation is an angular velocity or a
//moment, and is reversed where a game's axes are the mirror image of Core's.
enum class Quantity { vector, rotation };

//What a game's frame needs of one helicopter beyond its axes
struct Frame {
    //Arma only - its boundingCenter command. Arma's packs declare panel positions in Object Builder's
    //coordinates, and Arma's model frame is offset from those by it. No other game has one.
    Vec3 armaBoundingCenter;
};

//What a game knows of a helicopter's motion, all of it in the game's own world axes
struct FrameMotion {
    Vec3 position;          //m
    Vec3 velocity;          //m/s
    Vec3 angularVelocity;   //rad/s
    Vec3 forward;           //the aircraft's forward axis
    Vec3 up;                //its up axis
};

const Matrix3& frameMatrix(Game game, Axes axes);
Vec3 frameToCore(Game game, Axes axes, Quantity quantity, const Vec3& value);
Vec3 frameFromCore(Game game, Axes axes, Quantity quantity, const Vec3& value);
void frameMotion(Heli& heli, Game game, const FrameMotion& motion);
Vec3 frameDeclaredPosition(const Heli& heli, const Vec3& declared);

}

#endif
