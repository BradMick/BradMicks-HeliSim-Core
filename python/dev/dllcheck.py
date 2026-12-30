"""The BET rotor in the DLL against the BET rotor on the rig: the same flight through both, frame by frame.

helisim_dll/check/rotorCheck.cpp flies the DLL's own code, built from the objects of the last DLL build. rotor.py flies the same 30
seconds here. Every force, moment, thrust and torque of each rotor, and what the collective adds to its thrust, is compared, and the largest difference is printed.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/dllcheck.py

Build the DLL first (msbuild, Release): the check is of what was built last, and stops if a rotor source is newer. It says nothing of the
SQF. Nothing is written but the check's own files, in the system's temporary folder.
"""
import glob
import math
import os
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import airframe as A  # noqa: E402
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import rotor as R  # noqa: E402

CORE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DLL = os.path.join(CORE, 'helisim_dll')
OBJECTS = os.path.join(DLL, 'x64', 'Release', 'obj')
VSWHERE = r'C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe'
FILES = ('helisim_airfoils.hpp', 'helisim_rotor.hpp')
COM = (0.0, 1.952, -0.895)  # m, any will do: both sides take the same
CLOSE = 1e-3  # N and Nm: past it the two are not the same
NAMES = ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz', 'thrust', 'torque', 'per deg')


def build(folder):
    """rotorCheck.exe, linked to the DLL's objects."""
    #The project's own: a source since deleted leaves its object behind
    with open(os.path.join(DLL, 'bmkhs_helisim_core.vcxproj'), encoding='utf-8-sig') as f:
        names = re.findall(r'<ClCompile Include="(?:[^"]*[\\\\/])?([^"\\\\/]+)\.cpp"', f.read())
    objects = [os.path.join(OBJECTS, n + '.obj') for n in names]
    if not objects or not all(map(os.path.exists, objects)):
        raise SystemExit('The DLL\'s objects are not all in %s: build the DLL first' % OBJECTS)
    built = os.path.getmtime(os.path.join(OBJECTS, 'rotorBlade.obj'))
    newer = [f for f in glob.glob(os.path.join(DLL, 'functions', 'rotor', '*.*')) if os.path.getmtime(f) > built]
    if newer:
        raise SystemExit('%s changed since the DLL was built: build it first' % ', '.join(os.path.basename(f) for f in newer))
    found = subprocess.run([VSWHERE, '-products', '*', '-latest', '-property', 'installationPath'], capture_output=True, text=True).stdout.strip()
    if not found:
        raise SystemExit('No Visual Studio C++ tools found')
    with open(os.path.join(folder, 'objects.rsp'), 'w') as f:
        f.write('\n'.join('"%s"' % o for o in objects))
    with open(os.path.join(folder, 'build.cmd'), 'w') as f:
        f.write('@echo off\ncall "%s\\VC\\Auxiliary\\Build\\vcvars64.bat" >nul\ncd /d "%s"\n' % (found, folder))
        f.write('cl /nologo /std:c++20 /EHsc /O2 /MD /DBMKHS_HELISIM_CORE_EXPORTS /I "%s" /I "%s" "%s" /Fe:rotorCheck.exe @objects.rsp /link /LTCG\n' % (
            DLL, os.path.join(CORE, 'addons', 'helisim'), os.path.join(DLL, 'check', 'rotorCheck.cpp')))
    env = dict(os.environ, CL='', PATH=os.environ['PATH'] + ';' + os.path.dirname(VSWHERE))
    done = subprocess.run(['cmd', '/c', os.path.join(folder, 'build.cmd')], capture_output=True, text=True, env=env)
    if done.returncode:
        raise SystemExit('rotorCheck does not build:\n' + done.stdout + done.stderr)
    return os.path.join(folder, 'rotorCheck.exe')


def flight(t, designRpm):
    """The controls, velocity, turn rates, rotor drive and height at t: rotorCheck.cpp's, line for line."""
    controls = (0.5 + 0.6 * math.sin(1.3 * t) + 0.05, 0.15 + 0.5 * math.cos(0.9 * t) - 0.03, 0.7 * math.sin(0.7 * t), 0.45 + 0.35 * math.sin(0.4 * t))
    vel = [3.0 * math.sin(t), 40.0 + 25.0 * math.sin(0.3 * t), 12.0 * math.sin(0.5 * t)]
    turning = [0.6 * math.sin(1.1 * t), 0.8 * math.cos(1.7 * t), 0.3 * math.sin(0.8 * t)]
    #The rig leaves the pack's taxi fade out of its trims; Core has it on the cyclic
    fade = E.CFG.get('cyclicFade')
    if fade:
        scale = E.math_linear_interp([[fade[1], fade[0]], [fade[2], 1.0]], controls[3])[1]
        controls = (controls[0] * scale, controls[1] * scale) + controls[2:]
    return controls, vel, turning, designRpm * min(t / 5.0, 1.01), 8.0 + 7.5 * math.sin(0.6 * t)


if __name__ == '__main__':
    designRpm = E.CFG['Engines']['Engine01']['designRpm']
    with tempfile.TemporaryDirectory() as folder:
        config = os.path.join(folder, 'pack.hpp')
        with open(config, 'w') as f:
            f.write('class BMKHS_HeliSim {\n%s\n};\n' % '\n'.join('#include "%s"' % os.path.join(E.AH64_CONFIG, n).replace('\\', '/') for n in FILES))
        out = subprocess.run([build(folder), config, str(designRpm)] + [str(v) for v in COM], capture_output=True, text=True)
    if out.returncode:
        raise SystemExit(out.stdout + out.stderr)
    flown = {(int(r[0]), int(r[1])): [float(v) for v in r[2:]] for r in (line.split() for line in out.stdout.splitlines()) if r and r[0].isdigit()}

    #Core takes the speed of sound from the air's temperature, 15 C here
    R.SOUND_SPEED = math.sqrt(1.4 * 287.05 * 288.15)
    rotors = [R.Rotor(E.CFG, i, A.AIRFOILS) for i in range(int(E.CFG['numRotors']))]
    #The DLL's first blade starts out to the right
    for r in rotors:
        r.azimuth, r.wantSlope = math.pi / 2.0, True
    dt, worst, most, seen = 1.0 / 30.0, [[0.0] * len(NAMES) for _ in rotors], [0.0] * len(rotors), 0
    for frame in range(900):
        controls, vel, turning, rpm, height = flight(frame * dt, designRpm)
        for i, r in enumerate(rotors):
            F, M, thrust, torque = r.step(controls, vel, turning, 1.1448, rpm, list(COM), controls[3], dt, height + r.pos[2])
            if (frame, i) in flown:
                seen += 1
                here = F + M + [thrust, torque, r.thrustPerDeg]
                worst[i] = [max(w, abs(p - q)) for w, p, q in zip(worst[i], here, flown[frame, i])]
                most[i] = max(most[i], abs(thrust))
    if seen != len(flown) or not seen:
        raise SystemExit('%d of the DLL\'s %d lines compared: the two did not fly the same frames' % (seen, len(flown)))
    print('%d moments compared. The largest difference, N and Nm:' % seen)
    print('rotor   | ' + ' '.join('%8s' % n for n in NAMES) + ' | most thrust, N')
    for i, r in enumerate(rotors):
        print('%d %-5s | ' % (i + 1, 'tail' if r.type == R.TAIL else 'main') + ' '.join('%8.1e' % w for w in worst[i]) + ' | %.0f' % most[i])
    if max(map(max, worst)) > CLOSE:
        print('\nNOT THE SAME: over %g' % CLOSE)
        sys.exit(1)
    print('\nThe same, to %g' % CLOSE)
