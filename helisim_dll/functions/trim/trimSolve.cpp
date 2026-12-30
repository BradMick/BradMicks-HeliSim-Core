/* ----------------------------------------------------------------------------
Function: trimSolve

Description:
    The controls that hold the aircraft as it is - its speed, attitude, weight
    and air: the collective, and the cyclic and pedal trim. The lift along the
    world's vertical meets the weight and the three moments are nil; the
    attitude is the aircraft's own, so the forces along and across it are left
    to the pilot. With a collective given it is held, and only the moments are
    solved. Newton's method from mid collective, each control's effect found by
    moving it a little (python/dev/trim6.py's way). A control that runs out
    stops at its end.

Parameters:
    heli       - The helicopter [Heli]
    settled    - The rotors' state: where the solve settles them from, and where it leaves them [RotorState]
    collective - Held at this, 0 to 1; none, solved [Number, optional]

Returns:
    The controls, the torque and each rotor's demand they take, the stabilator there, and
    whether they trimmed it [TrimSolution]
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"

#include <algorithm>
#include <cmath>

namespace bmkhs {

TrimSolution trimSolve(const Heli& heli, RotorState& settled, std::optional<double> collective) {
    const double weight = heli.mass.gwt * GRAVITY;
    //vectorWorldToModel - the world's up along the aircraft's right, forward and up axes
    const Vec3 right = vectorCrossProduct(heli.sim.vectorDir, heli.sim.vectorUp);
    const Vec3 up{right.z, heli.sim.vectorDir.z, heli.sim.vectorUp.z};

    //What is left over: the lift short of the weight, and the three moments
    const auto residual = [&](const TrimControls& controls, TrimSolution* found = nullptr) {
        const TrimForces forces = trimForces(heli, controls, &settled);
        if (found) {
            found->torque             = forces.torque;
            found->rotorTq            = forces.rotorTq;
            found->stabilatorPosition = forces.stabilatorPosition;
        }
        return std::array<double, 4>{
            vectorDotProduct(forces.force, up) - weight, forces.moment.x, forces.moment.y, forces.moment.z};
    };

    //The collective held: neither it nor the lift is solved
    const std::size_t first = collective ? 1 : 0;
    const std::size_t count = 4 - first;
    const TrimControls low{0.0, -1.0, -1.0, -1.0};
    const TrimControls high{1.0, 1.0, 1.0, 1.0};
    TrimControls controls{collective.value_or(0.5), 0.0, 0.0, 0.0};
    bool converged = false;
    for (int iteration = 0; iteration < TRIM_SOLVE_ITERATIONS; ++iteration) {
        const std::array<double, 4> left = residual(controls);

        //Each control's effect - moved toward the middle at its end
        std::vector<std::vector<double>> effect(count, std::vector<double>(count));
        for (std::size_t j = first; j < 4; ++j) {
            TrimControls moved = controls;
            const double delta = (controls[j] + TRIM_SOLVE_DELTA > high[j]) ? -TRIM_SOLVE_DELTA : TRIM_SOLVE_DELTA;
            moved[j] += delta;
            const std::array<double, 4> leftMoved = residual(moved);
            for (std::size_t k = first; k < 4; ++k) effect[k - first][j - first] = (leftMoved[k] - left[k]) / delta;
        }
        std::vector<double> wanted;
        for (std::size_t k = first; k < 4; ++k) wanted.push_back(-left[k]);
        const std::optional<std::vector<double>> step = mathSolveLinear(effect, wanted);
        if (!step) break;

        //Each step held to its largest, and each control to its travel
        double largest = 0.0;
        for (std::size_t j = first; j < 4; ++j) {
            const double move = std::clamp((*step)[j - first], -TRIM_SOLVE_STEP_MAX, TRIM_SOLVE_STEP_MAX);
            const double next = std::clamp(controls[j] + move, low[j], high[j]);
            largest     = std::max(largest, std::abs(next - controls[j]));
            controls[j] = next;
        }
        if (largest < TRIM_SOLVE_DONE) {
            converged = true;
            break;
        }
    }

    TrimSolution solution;
    solution.controls = controls;
    const std::array<double, 4> left = residual(controls, &solution);
    bool atStop = false;
    for (std::size_t j = first; j < 4; ++j) atStop = atStop || controls[j] == low[j] || controls[j] == high[j];
    solution.trimmed = converged && !atStop && (collective || std::abs(left[0]) <= TRIM_SOLVE_LIFT_TOL * weight);
    return solution;
}

}
