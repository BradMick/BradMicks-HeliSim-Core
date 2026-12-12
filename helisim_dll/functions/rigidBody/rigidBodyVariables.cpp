/* ----------------------------------------------------------------------------
Function: rigidBodyVariables

Description:
    Declares Core's rigid body: the airframe's inertia tensor and the state Core
    keeps while it moves and turns the aircraft itself (rigidBodyUpdate).

    The SQF's EpeContactStart handler, which notes when the aircraft touches
    something, is the sim's Sim.epeContactStart, taken by rigidBodyUpdate.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

namespace bmkhs {

void rigidBodyVariables(Heli& heli, const Config& config) {
    //Inertia tensor about the center of mass, model space (x right, y forward, z up), kg m2: inertia[] its diagonal
    //{pitch, roll, yaw}, inertiaProducts[] its off-diagonal terms {xy, xz, yz}. The sim turns the aircraft on its own.
    const std::vector<double> inertia  = configNumbers(getArray(config, "inertia"));
    const std::vector<double> products = configNumbers(getArray(config, "inertiaProducts"));
    Matrix3 tensor{};
    Matrix3 inverse{};
    if (heli.useCoreRigidBody) {
        if (inertia.size() != 3 || products.size() != 3 || std::any_of(inertia.begin(), inertia.end(), [](double x) { return x <= 0.0; })) {
            utilConfigError(heli, "[BMKHS] RIGID BODY CONFIG ERROR: useCoreRigidBody = 1 needs inertia[] = {pitch, roll, yaw} and"
                " inertiaProducts[] = {xy, xz, yz} in kg m2. The sim's physics moves this aircraft.");
            heli.useCoreRigidBody = false;
        } else {
            const double xx = inertia[0], yy = inertia[1], zz = inertia[2];
            const double xy = products[0], xz = products[1], yz = products[2];
            tensor = {{{xx, xy, xz}, {xy, yy, yz}, {xz, yz, zz}}};
            const double det = determinant(tensor);
            inverse = {{
                {(yy * zz) - (yz * yz), (xz * yz) - (xy * zz), (xy * yz) - (xz * yy)},
                {(xz * yz) - (xy * zz), (xx * zz) - (xz * xz), (xy * xz) - (xx * yz)},
                {(xy * yz) - (xz * yy), (xy * xz) - (xx * yz), (xx * yy) - (xy * xy)}
            }};
            for (auto& row : inverse.m) {
                for (double& value : row) value = value * (1.0 / det);
            }
        }
    }

    //Every field as it starts - see RigidBody
    heli.rigidBody = RigidBody{};
    heli.rigidBody.inertiaTensor        = tensor;
    heli.rigidBody.inertiaTensorInverse = inverse;
}

}
