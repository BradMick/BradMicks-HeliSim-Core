# HeliSim DLL port - plan

Status: IN PROGRESS.

## 2026-11-27 session - skeleton and declaration reader built; committed

- Branch `feature/helisim-dll`, off `release/1.6.0` (`d4fd525`, 1.6.0.0).
- `helisim_dll/` created: `bmkhs_helisim_core.sln` / `.vcxproj` (x64, v143), `functions/core/` with
  `core.h`, `coreInit.cpp`, `coreConfig.cpp` and `coreUpdate.cpp`.
- The three exports are stubs - they build and export, and do nothing. No flight model yet.
- `fuel.hpp` and `gStress.hpp` adjusted so the C++ reads them (3.6). HEMTT check and build pass,
  185 SQF files, no new warning; a C++ compile of all nine headers reads the values back right.
- Work item 2, the declaration reader, built in `functions/config/`. Read against HEMTT's own
  parse of all seven packs - 663 classes, 13,456 values, no difference. `coreConfig` reads a pack's
  file through it; `useSystems` is the first value taken from one.
- Work items 1 and 2 done. Next: item 3, the flying path.

## 1. What it is

Core as one C++ library, `bmkhs_helisim_core.dll` - the same model and the same pack contract,
callable from Arma 3, DCS and Unity. The SQF in `addons/helisim/` is what it is ported from and
what it is checked against.

## 2. Decisions (user, 2026-11-27)

- One DLL, `bmkhs_helisim_core`. It is the authoritative HeliSim DLL; no earlier DLL work is
  carried over.
- Arma 3, DCS and Unity all call it, so it has an entry for each. DCS first.
- Shared: one installed Core that every pack depends on, not a copy in each pack.
- Ported from Core 1.6.
- A port, written as efficient C++. Arma's conventions are not kept where they make no sense in
  C++ - no `fn_` prefix on the files.
- A helicopter's variables are typed fields, named as in the SQF without the `bmkhs_` prefix.
- Constants are Core's own headers (`core.hpp` and the rest), included by the C++. One copy, so the
  SQF and the DLL cannot diverge.
- The C++ is in namespace `bmkhs`.
- One C++ file per function, as the SQF has them - separated, for readability.
- Each stage is committed as a save point once it has passed cleanly - it builds without error, or
  the user has flown and tested it - so a good change is never lost in with a bad one.
- The simple rotor only. The BET rotor is not ported.
- A pack declares in the existing `.hpp` structure - `class BMKHS_HeliSim`, one file per domain,
  the same field names. It does not diverge.
- Force output takes an optional delta time: with it the force is multiplied by the frame time,
  as Core does before Arma's `addForce`; without it the force is plain, for DCS and Unity.
- Rigid bodies are handled differently in DCS and Unity than in Arma.
- The source is top-level `helisim_dll/`. Under `addons/` HEMTT (1.18.3) takes the folder for an
  addon: it stops on the missing prefix, then reads each `.cpp` as a config and stops there.
- First aircraft: the AH-6J in DCS, on the OH-6A pack's data to begin with.

## 3. Target design

### 3.1 The layout follows the SQF's groups

- `helisim_dll/functions/<group>/<name>.cpp` for `addons/helisim/functions/<group>/fn_<name>.sqf`.
- A function carries its CfgFunctions class name: `bmkhs_fnc_coreInit` is `coreInit`.
- Each group's declarations are in `<group>.h` beside its functions.
- The same function header block as the SQF.

### 3.2 What a pack calls

The same three calls as in Arma:

- `coreInit(heli)` then `coreConfig(heli, config)`, once per aircraft.
- `coreUpdate(heli, deltaTime)`, once per frame. It runs the whole frame.

`deltaTime` is the caller's: `fn_stateDeltaTime` reads Arma's clock, and the DLL reads no sim's.

`coreConfigErrors(heli)` hands the caller the config errors for its own log - the DLL has none. It
stands in for the RPT line and the on-screen line `fn_utilConfigError` writes.

The header a pack includes is `helisim_dll/bmkhs_helisim_core.h`.

### 3.3 The DLL calls no sim

The SQF reads Arma and pushes forces itself (`addForce`, 12 calls outside the BET rotor). The DLL
cannot, with three callers. Every caller passes the aircraft's state in and takes forces out; in
Arma a thin SQF layer does it.

### 3.4 Declarations

- DCS and Unity hand the DLL the pack's `.hpp` files and it reads them.
- In Arma the declarations are in the game's config, so the SQF layer passes them across.

The reader is `functions/config/`. It is not a port - it stands in for what Arma does with a
config - so its functions carry the names of the commands the SQF calls: `getNumber`, `getText`,
`getArray`, `isNumber`, `isText`, `isArray`, `isClass`, and `configClass` for `>>`. A property not
declared gives 0, "" and an empty array, as the SQF relies on.

- It reads what the seven packs use: `#include` of a file beside the one that names it, `#define`
  with or without arguments, `#undef`, `#ifdef`, `#ifndef`, `#else`, `#endif`; classes, a class
  inheriting another, numbers, text, arrays inside arrays.
- It stops with the file, line and reason on anything else - `#if`, the `#` and `##` operators,
  `delete`, `[] +=`, an `#include` of an Arma path. No pack's declarations use them.
- Declarations are read once, in `coreConfig`. Nothing is looked up per frame.

### 3.5 Mass and centre of mass - proposed, not yet agreed

`fn_massUpdate` totals the load from the declarations and that part is the same everywhere. Only
the last step differs:

- Core-owned (Arma; Unity if wanted): Core works out mass and centre of mass and the caller sets them.
- Host-owned (DCS): the sim reports mass, centre of mass and inertia, Core flies on those, and fuel
  burned goes back as a change in mass.

### 3.6 Constants - one copy, in Core's headers

The C++ includes `addons/helisim/functions/<group>/*.hpp` as they are. A value is changed there
and nowhere else.

- A list is written once as its values, `GSTRESS_LIMITS_VALUES`, and the header wraps it for
  whoever includes it: `[...]` for SQF, `{...}` for C++. The SQF that uses `GSTRESS_LIMITS` is
  unchanged.
- A division is written in decimals, `(20.0/60.0)`. C++ divides two whole numbers as whole
  numbers, so `(20/60)` is 0 there and 0.333 in SQF.
- The headers are included in `.cpp` files only, after the standard ones. Their names are short -
  `MAIN`, `TAIL`, `LEFT`, `RIGHT`, `TOP` - and would rename anything that followed.

## 4. Work, in order

1. DLL skeleton - the project and the three exports. DONE.
2. Declaration reader - `class BMKHS_HeliSim` from the `.hpp` files. Checked by loading the OH-6A
   pack. DONE - and against HEMTT's parse of all seven packs.
3. The flying path, in `fn_coreUpdate`'s order: environment, state, mass, engine, transmission,
   simple rotor, fuselage, wings. Each checked against the SQF before the next.
4. AH-6J pack for DCS: its declarations and a thin EFM DLL that calls Core.
5. Its cockpit, from what Core publishes.
6. The old flight model and systems come out of the AH-6J.
7. The rest of Core - systems, FMC, damage - then the Arma and Unity entries.

## 5. Open

- `heli` is a number the caller passes, as the SQF is passed `_heli`. To confirm.
- A pack with variants picks its declarations by vehicle class in Arma - the H-60's seat macros,
  the Bo 105's `BO105_SWOOPER`. The reader takes one file, and no defines from the caller yet.
- `"true" configClasses` in the SQF: whether Arma lists the classes a class inherits. Needed for
  item 3; not yet sourced.
- Names are matched without regard to case, as Arma is understood to. Not yet sourced.
- The path given to `coreConfig` is read in the system's code page.
- `BMKHS_FM_DEBUG`, `BMKHS_FORCES_DEBUG` (`core.hpp`) and `NET_STATE_VARS` (`netState.hpp`) are SQF
  expressions, not constants. Left as they are; the C++ does not use them.
- The header changes of 3.6 are checked with HEMTT and a C++ compile. Not yet run in Arma.
- The AH-64D pack's copy of `fuel.hpp` still has `(20/60)`. Same value in SQF; it comes across at
  that pack's next refresh from Core.
- Two packs built against different Core versions: Windows gives a second load of a DLL the one
  already loaded under that name.
- Whether DCS loads a shared DLL from another mod's folder. To test in DCS.
- Arma's limits on `callExtension` - buffer size, argument count, cost per frame. Not yet sourced.
- Pack positions are measured from the Arma model's origin; a DCS model has its own.
- The OH-6A pack is on Core 1.4.3: it has no `pidRateCommandPitch[]`, `pidRateCommandRoll[]` or
  `pidRateCommandYaw[]`, which 1.6 requires. Needed once the keyboard input is ported.
