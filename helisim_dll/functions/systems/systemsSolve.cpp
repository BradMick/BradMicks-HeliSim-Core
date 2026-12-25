/* ----------------------------------------------------------------------------
Function: systemsSolve

Description:
    Walks the component graph from whatever changed, and nothing else.

    A component is woken by what it reads: a circuit whose value moved, a
    variable it is gated on, or its damage. If its own output moves, what reads
    that is woken in turn, until the queue empties. One mid-transition, a
    spooling APU, keeps itself awake.

    A store's charge is state, not supply, so stores deliver first and their
    charge moves last, off the solved result. That cuts the loop of an
    accumulator starting the APU that drives the pumps that refill it.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s [Number]

Returns:
    Nothing. Does nothing without systems modelled
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <deque>

#include "functions/systems/systems.hpp"

namespace bmkhs {

void systemsSolve(Heli& heli, double deltaTime) {
    if (!heli.useSystems) return;
    Systems& systems = heli.systems;

    //Before the sweep: a control feeds a variable, and the sweep is what turns that into a wake.
    controlsUpdate(heli);

    std::deque<SystemRef> queue;
    const auto component = [&](SystemRef ref) -> SystemComponent& {
        return (ref.kind == SystemKind::producer) ? systems.sysProducers[ref.index]
             : (ref.kind == SystemKind::converter) ? systems.sysConverters[ref.index]
             : systems.sysStorage[ref.index];
    };
    const auto queued = [&](SystemRef ref) -> bool& {
        return (ref.kind == SystemKind::control) ? heli.controls.ctrlList[ref.index].queued : component(ref).queued;
    };
    const auto wake = [&](SystemRef ref) {
        if (queued(ref)) return;
        queued(ref) = true;
        queue.push_back(ref);
    };
    const auto dirtyCircuit = [&](const std::string& circuit) {
        const auto readers = systems.sysReaders.find(circuit);
        if (readers == systems.sysReaders.end()) return;
        for (const SystemRef ref : readers->second) wake(ref);
    };
    const auto dirtyFeeds = [&](SystemRef ref) {
        for (const std::string& circuit : component(ref).feeds) dirtyCircuit(circuit);
    };
    //Every component, in the order the walk takes them
    const auto forEachComponent = [&](const auto& visit) {
        for (std::size_t i = 0; i < systems.sysProducers.size(); ++i)  visit(SystemRef{SystemKind::producer, static_cast<int>(i)});
        for (std::size_t i = 0; i < systems.sysConverters.size(); ++i) visit(SystemRef{SystemKind::converter, static_cast<int>(i)});
        for (std::size_t i = 0; i < systems.sysStorage.size(); ++i)    visit(SystemRef{SystemKind::storage, static_cast<int>(i)});
    };

    //A switch thrown is a dependency like any other
    for (SystemWatcher& watcher : systems.sysWatchers) {
        const VarValue now = varGet(heli, watcher.name);
        if (watcher.last && *watcher.last == now) continue;
        watcher.last = now;
        for (const SystemRef ref : watcher.refs) wake(ref);
    }

    //So is damage, which has no variable to watch
    forEachComponent([&](SystemRef ref) {
        SystemComponent& c = component(ref);
        if (c.damageRole.empty()) return;
        const double damage = damageGet(heli, c.damageRole, c.index);
        if (damage != c.dmgLast) {
            c.dmgLast = damage;
            wake(ref);
        }
    });

    //Nr comes from the flight model, and wakes the drivetrain when it changes.
    if (systemCircuitFeed(heli, "Nr", "rotor", heli.state.rtrRpm)) dirtyCircuit("Nr");

    //Stores supply before anything has been solved.
    for (std::size_t i = 0; i < systems.sysStorage.size(); ++i) {
        const int index = static_cast<int>(i);
        if (systemStorage(heli, index, deltaTime, false)) dirtyFeeds({SystemKind::storage, index});
    }

    //Anything mid-transition asked for this frame when it last ran.
    forEachComponent([&](SystemRef ref) {
        if (component(ref).awake) wake(ref);
    });

    //Each component that moves dirties what it feeds, so the walk goes as far as the change does and stops.
    for (int guard = 0; !queue.empty() && guard < SYS_WALK_LIMIT; ++guard) {
        const SystemRef ref = queue.front();
        queue.pop_front();
        queued(ref) = false;

        bool moved = false;
        switch (ref.kind) {
            case SystemKind::producer:  moved = systemProducer(heli, ref.index, deltaTime); break;
            case SystemKind::converter: moved = systemConverter(heli, ref.index); break;
            case SystemKind::storage:   moved = systemStorage(heli, ref.index, deltaTime, false); break;
            //A control feeds no circuit. -1 is re-check where it already is.
            case SystemKind::control:   control(heli, ref.index, -1); break;
        }
        if (moved) dirtyFeeds(ref);
    }
    for (const SystemRef ref : queue) queued(ref) = false;

    //Charge moves last, off the solved result.
    for (std::size_t i = 0; i < systems.sysStorage.size(); ++i) systemStorage(heli, static_cast<int>(i), deltaTime, true);

    systemCircuitState(heli);
    systemConsumer(heli);

    //Last: a spring-back is released only once the walk has read it.
    controlsRelease(heli);
}

}
