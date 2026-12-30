# To do

## An empty aircraft spawned in the air lands with its engine running
Core puts it on the ground (`core/fn_corePlaceEmpty.sqf`), but it is not cold. Core had not started it, so it is Arma's own engine: still on, or its rotor slowing down.
To tell which, before anyone gets in: `[isEngineOn cursorObject, cursorObject getVariable "bmkhs_engState", cursorObject getVariable "bmkhs_rtrRpm"]`. True 15 s after it is down means
the first player in gets it running.

## Engine start can't reach its TGT peak with a late light-off
`fn_engineGovernor` caps the start fuel at idle fuel below idle Ng:
`(_base + ((1.0 - _base) * _ng / _idleNg)) min 1.0`. Lighting at 15% Ng, idle fuel was rich
enough to peak about 653 C; at the AH-64D's real light-off, 23% Ng, the compressor moves more air
and the start peaks around 490 C in game (482 C in the rig). `startFuelBase` can't fix it: even at
1.0 the rig peaks at 558 C.

- Lift the `min 1.0` so a `startFuelBase` above 1 meters acceleration fuel richer than idle at
  light-off, tapering to idle fuel at idle Ng. A base of 1 or less is unchanged, so no pack moves.
- Port it to `python/dev/engine.py`, then fit `startFuelBase` to about 653 C lighting at 23% Ng
  in the AH-64D and the UH-60 (both moved to 23%).
- The bench's `EXPECTED` light-off time (2.6 s) belongs to the old 15% light-off; it moves to
  about 5.7 s.

## The packs, from the 1.4.0 list
- `drivetrainDrag` is declared by the AH-64D and the MH-47G only. It moves the torque everywhere, so it goes in with a refit, when each aircraft is opened.
- `compressor_map.py` scales the low end on the engine's own pressure ratio and takes an idle rating with its own efficiency. Which packs' maps were
  rebuilt with it, with their real idle point, is not recorded.

## Flight controls, not built
From the flight controls refactor. What it built is in the guide, "The FMC", and in `fmc.hpp`.

- CH-47: the pitch reference taken from the stick's trim, so the hover holds with the stick anywhere. With the trim centered the reference is the hover's
  attitude, 4 deg up.
- Hold sub-modes the pilot arms with a key, inside their speed bands (the 47's TRC and position hold).
- The flight director shown and not flown: it works out its commands and moves nothing (the CPLR button).
- The altitude hold's source chosen by the pilot, radar or barometric.
- A flight director for the MH-47G, from the CH-47F's manual.
- A 1 deg/s coordinated turn from the lateral beep. No design yet.
- Auto pedal tuned in each attitude hold regime: position, velocity and attitude.
- The UH-60's flight director will not engage in the hover under its `floorKts`, 50 kt, and says nothing. Whether to keep the floor is open.
- Later: indicated airspeed; the stabilator by hand; the director's VS, GO AROUND and HOV; SAS channels; the longitudinal cyclic trim by hand; torque
  limiting by pushing the collective down.

Built, not flown on the MH-47G: airspeed hold capturing once the speed settles, the altitude beep, and its longitudinal cyclic trim's altitude columns above 40 kt,
which carry the hover row's offset up and are not checked against the chart.

## Rain: one thing to measure
Rain is in the environment model (AIRCRAFT_GUIDE, "How the air is solved"). Still to measure in game:
what Arma's `rain` reads when the rain slider is up but overcast is under 0.7, where the BI wiki
says rain cannot fall. If it reads above 0 with no rain falling, the model cools air under a dry sky.

