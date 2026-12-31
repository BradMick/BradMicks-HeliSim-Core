# BMKHS HeliSim Core

An airframe-agnostic helicopter flight model and systems simulation for Arma 3.

Core provides the model and the functions; it knows no aircraft. An aircraft is
built by shipping a companion pack that declares what that airframe has - its
rotor, engines, components and cockpit controls - and Core reads those
declarations. Adding a third generator is a config change, not a code change.

## Building

    hemtt build      # dev build, produces .hemttout/build/addons/bmkhs_helisim.pbo
    hemtt release    # signed release archive

Depends only on vanilla Arma and CBA. No mod dependencies.

An aircraft mod built on Core commits its own copy of the Core headers it
includes, so it builds without Core checked out beside it. See "Building your mod
against Core's headers" in `docs/AIRCRAFT_GUIDE.md`.

### The DLL

`helisim_dll/` is Core as a C++ library, `bmkhs_helisim_core.dll`, for Arma 3, DCS and Unity.
It flies the AH-6J in DCS, and whole aircraft in Arma as a test: the Core: SQF / DLL key (End) switches between the two in flight, with BattlEye off. See `docs/DLL_PORT_PLAN.md`.

    msbuild helisim_dll\bmkhs_helisim_core.sln /p:Configuration=Release /p:Platform=x64

Needs Visual Studio with the v143 C++ toolset. Produces
`helisim_dll/x64/Release/bmkhs_helisim_core.dll`. For Arma, copy it to `bmkhs_helisim_core_x64.dll` at the repository's root, then `hemtt build`.

## Documentation

| file | is |
|---|---|
| `docs/AIRCRAFT_GUIDE.md` | step by step: taking an aircraft from nothing to full systems, including how your mod builds against Core's headers |
| `addons/helisim/components.hpp` | field reference for components |
| `addons/helisim/controls.hpp` | field reference for switches, buttons and levers |
| `python/dev/` | the rig: the flight model outside the game, and the tools that fit an aircraft's tables to its real numbers. Each file opens with how to run it; the guide's "Refitting an aircraft, start to finish" gives the order, "The blade element rotor" its own |
| `python/dev/fits/` | per aircraft: the fit record, and the targets file the whole-aircraft fit is solved against |
| `docs/DLL_PORT_PLAN.md` | the C++ port: what is decided, its design, the order of work, and what is open |
| `helisim_dll/check/` | the DLL's side of `python/dev/dllcheck.py`, which flies the DLL's rotor and the rig's together, and of `dlltrim.py`, which trims the aircraft on the DLL's own code |
| `TODO.md` | what is known and not built |

Start with the guide. The two `.hpp` files are the authority on what each field
means, and they sit beside the code so they stay honest.
