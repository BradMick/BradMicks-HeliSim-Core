"""The pitch attitude in level flight and with the collective full down, flown on the DLL's own code.

helisim_dll/check/trimCheck.cpp solves both on the objects of the last DLL build, wings level, from the pack's config as the game reads
it. None of the rig's flight model is used: rotor.py and airframe.py are not in it.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/dlltrim.py --targets python/dev/fits/<pack>_targets.txt --config <pack>\\config\\<the file with class BMKHS_HeliSim>
         python python/dev/dlltrim.py --targets <file> --config <file> --kt 60 77 90 107

Build the DLL first (msbuild, Release): it stops if a source is newer than the build. Nothing is written but its own files, in the
system's temporary folder.
"""
import argparse
import glob
import os
import subprocess
import tempfile

import dllcheck as C  # reads BMKHS_CONFIG at import
import trim6 as T


def build(folder):
    """trimCheck.exe, linked to the DLL's objects as dllcheck.py links rotorCheck.exe."""
    built = os.path.getmtime(os.path.join(C.DLL, 'x64', 'Release', 'bmkhs_helisim_core.dll'))
    newer = [f for f in glob.glob(os.path.join(C.DLL, 'functions', '**', '*.*'), recursive=True) if os.path.getmtime(f) > built]
    if newer:
        raise SystemExit('%s changed since the DLL was built: build it first' % ', '.join(os.path.basename(f) for f in newer))
    C.build(folder)
    with open(os.path.join(folder, 'build.cmd')) as f:
        script = f.read().replace('rotorCheck', 'trimCheck')
    with open(os.path.join(folder, 'build.cmd'), 'w') as f:
        f.write(script)
    env = dict(os.environ, CL='', PATH=os.environ['PATH'] + ';' + os.path.dirname(C.VSWHERE))
    done = subprocess.run(['cmd', '/c', os.path.join(folder, 'build.cmd')], capture_output=True, text=True, env=env)
    if done.returncode:
        raise SystemExit('trimCheck does not build:\n' + done.stdout + done.stderr)
    return os.path.join(folder, 'trimCheck.exe')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--targets', required=True, help='the aircraft\'s targets file: its weight, air and centers')
    ap.add_argument('--config', required=True, help='the pack\'s file that declares class BMKHS_HeliSim')
    ap.add_argument('--kt', type=float, nargs='*', default=[60.0, 77.0, 90.0, 107.0])
    a = ap.parse_args()
    a.gwt = a.pa = a.fat = a.bc = a.cg = None
    targets = T.load_targets(a.targets)
    gwt, pa, rho, bc, cg = T.conditions(a, targets)
    if pa:
        raise SystemExit('Sea level only: the targets file gives %.0f ft' % pa)
    with tempfile.TemporaryDirectory() as folder:
        out = subprocess.run([build(folder), a.config] + [str(v) for v in (gwt, rho, targets['cond'].get('fat', 15.0), *bc, *cg, *a.kt)],
                             capture_output=True, text=True)
    if out.returncode:
        raise SystemExit(out.stdout + out.stderr)
    print('The DLL\'s flight model. %.0f kg (%.0f lb), density %.4f, wings level' % (gwt, gwt / T.LB_TO_KG, rho))
    print('   kt | flight          | nose    | sideslip | coll  | ft/min | stick fwd  left | pedal  | torque | stabilator')
    for line in out.stdout.splitlines():
        r = line.split()
        if len(r) != 12 or r[0] not in ('0', '1'):
            print(line)
            continue
        v = [float(x) for x in r]
        print('  %3.0f | %s | %+6.2f  | %+6.2f   | %.3f | %+6.0f | %+.3f    %+.3f | %+.3f | %5.1f%% | %+5.1f %s' % (
            v[1], 'collective down' if v[0] else 'level          ', v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10],
            '' if v[11] <= 1.01e-4 else 'NO: %.5f of the weight left over' % v[11]))
