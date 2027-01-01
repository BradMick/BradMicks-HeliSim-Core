"""The holds, flown on the DLL itself: every frame is Core's own, as in the game.

helisim_dll/check/flightCheck.cpp starts the aircraft in the air, in trim, its engines running, on the objects of the last DLL build and
the pack's config as the game reads it. Core's rigid body moves it. None of the rig's flight model is used: rotor.py, airframe.py,
sixdof.py and loopbench.py are not in it.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/dllfly.py --targets python/dev/fits/<pack>_targets.txt --config <pack>\\config\\<the file with class BMKHS_HeliSim>
         python python/dev/dllfly.py --targets <file> --config <file> --hold pack 0.04,0.002,0.06,0.1/pack --drift 2 0 --step 1

--hold: the attitude hold, engaged in a hover with --drift on the aircraft, kt forward and right. Each PITCH/ROLL pair is posPitch[] and
posRoll[] of AttitudeHold in turn, pack for the pack's own. With --kt it is engaged at that speed: velocity hold over 5 kt, and attitude
hold over 40. --att gives attPitch[]/attRoll[] the same way.

--pickup: the collective's up key held for each time in turn from a foot off the ground, then let go: where it levels off.

Per pair: how far the nose and bank swing, how far off the spot it goes, the last 10 s, and how much of the time the hold is at its
authority. Hands and feet are off: auto pedal has the pedals, and the proportional collective holds the height.

Build the DLL first (msbuild, Release): it stops if a source is newer than the build. The program is kept in the system's temporary
folder and built again when the DLL or its source is newer.
"""
import argparse
import math
import os
import re
import subprocess
import tempfile

import dllcheck as C  # reads BMKHS_CONFIG at import
import trim6 as T

SOURCE = os.path.join(C.DLL, 'check', 'flightCheck.cpp')
MODES = ('pos', 'vel', 'att', 'spd')
KEYS = ('t', 'mode', 'on', 'avail', 'kt', 'pitch', 'bank', 'hdg', 'east', 'north', 'holdP', 'holdR', 'sasP', 'sasR', 'stickP', 'stickR', 'pedal', 'coll', 'ft', 'nr', 'tq', 'yaw', 'room')


def program():
    """flightCheck.exe, linked to the DLL's objects as dllcheck.py links rotorCheck.exe."""
    import glob
    dll = os.path.getmtime(os.path.join(C.DLL, 'x64', 'Release', 'bmkhs_helisim_core.dll'))
    newer = [f for f in glob.glob(os.path.join(C.DLL, 'functions', '**', '*.*'), recursive=True) if os.path.getmtime(f) > dll]
    if newer:
        raise SystemExit('%s changed since the DLL was built: build it first' % ', '.join(os.path.basename(f) for f in newer))
    folder = os.path.join(tempfile.gettempdir(), 'bmkhs_dllfly')
    os.makedirs(folder, exist_ok=True)
    exe = os.path.join(folder, 'flightCheck.exe')
    if os.path.exists(exe) and os.path.getmtime(exe) > max(dll, os.path.getmtime(SOURCE)):
        return exe
    C.build(folder)
    script = os.path.join(folder, 'build.cmd')
    with open(script) as f:
        text = f.read().replace('rotorCheck', 'flightCheck')
    with open(script, 'w') as f:
        f.write(text)
    env = dict(os.environ, CL='', PATH=os.environ['PATH'] + ';' + os.path.dirname(C.VSWHERE))
    done = subprocess.run(['cmd', '/c', script], capture_output=True, text=True, env=env)
    if done.returncode:
        raise SystemExit('flightCheck does not build:\n' + done.stdout + done.stderr)
    return exe


def hitpoints():
    """role:hitpoint,... from the pack's helisim_hitpoints.hpp, each role's in its order. Empty without the file."""
    path = os.path.join(os.environ['BMKHS_CONFIG'], 'helisim_hitpoints.hpp')
    if not os.path.exists(path):
        return ''
    with open(path, encoding='utf-8', errors='ignore') as f:
        found = re.findall(r'^\s*BMKHS_HITPOINT\((\w+),.*"(\w+)",\s*(\d+)\)', f.read(), re.M)
    return ','.join('%s:%s' % (role, name.lower()) for name, role, _ in sorted(found, key=lambda p: (p[1], int(p[2]))))


def fly(exe, config, given):
    """(observations, other lines) of one flight."""
    out = subprocess.run([exe, config] + ['%s=%s' % (k, ','.join(map(str, v)) if isinstance(v, (list, tuple)) else v) for k, v in given.items()],
                         capture_output=True, text=True)
    if out.returncode:
        raise SystemExit(out.stdout + out.stderr)
    rows, said = [], []
    for line in out.stdout.splitlines():
        r = line.split()
        try:
            rows.append(dict(zip(KEYS, map(float, r)))) if len(r) == len(KEYS) else said.append(line)
        except ValueError:
            said.append(line)
    return rows, [s for s in said if s.strip()]


def summary(rows, limit):
    """How far it swings and goes, over the flight and its last 10 s."""
    late = [o for o in rows if o['t'] >= rows[-1]['t'] - 10.0]
    span = lambda k, over: max(o[k] for o in over) - min(o[k] for o in over)
    far = lambda over: max(math.hypot(o['east'], o['north']) for o in over)
    still = lambda k: max([0.0] + [o['t'] for o in rows if abs(o[k] - sum(p[k] for p in late) / len(late)) > 0.5])
    return 'still after: pitch %4.1f bank %4.1f s | swing pitch %4.1f bank %4.1f deg, off %5.1f m | last 10 s: pitch %4.1f bank %4.1f deg, off %5.1f m, %4.1f kt | at its limit %3.0f%%' % (
        still('pitch'), still('bank'), span('pitch', rows), span('bank', rows), far(rows), span('pitch', late), span('bank', late), far(late), max(o['kt'] for o in late),
        100.0 * sum(1 for o in rows if max(abs(o['holdP']), abs(o['holdR'])) >= limit - 1e-4) / len(rows))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--targets', required=True, help='the aircraft\'s targets file: its weight, air and centers')
    ap.add_argument('--config', required=True, help='the pack\'s file that declares class BMKHS_HeliSim')
    ap.add_argument('--hold', nargs='*', default=['pack'], help='posPitch/posRoll rows kp,ki,kd,limit, either of them pack')
    ap.add_argument('--att', default='pack', help='attPitch/attRoll rows, the same')
    ap.add_argument('--sas', default='pack', help='the SAS\'s pitch row, kp,ki,kd,limit')
    ap.add_argument('--drift', type=float, nargs=2, default=(0.0, 0.0), help='kt forward and right as it is engaged')
    ap.add_argument('--pose', type=float, nargs=2, default=(0.0, 0.0), help='the pitch and bank it starts at, deg: + nose up, + right')
    ap.add_argument('--trim-off', type=float, nargs=2, default=(0.0, 0.0), help='how far the stick\'s trim is off the hover\'s as it is engaged, + forward, + left')
    ap.add_argument('--kt', type=float, default=0.0)
    ap.add_argument('--ft', type=float, default=140.0)
    ap.add_argument('--secs', type=float, default=40.0)
    ap.add_argument('--fps', type=float, default=40.0)
    ap.add_argument('--gwt', type=float, help='kg, in place of the targets file\'s')
    ap.add_argument('--cg', type=float, nargs=3, help='the center of mass, with --gwt')
    ap.add_argument('--pickup', type=float, nargs='*', default=[], help='the collective\'s up key held this long, s, from 1 ft off the ground at --ft, then let go: proportional collective')
    ap.add_argument('--turn', nargs='*', default=[], help='the pedal key in the hover, L:S or R:S, held that long, s, and let go')
    ap.add_argument('--step', type=float, default=1e9, help='seconds between printed lines: none without it')
    a = ap.parse_args()
    targets = T.load_targets(a.targets)
    a.bc = a.pa = a.fat = None
    gwt, pa, rho, bc, cg = T.conditions(a, targets)
    exe = program()
    print('The DLL: %.0f kg, %.0f kt, %.0f ft, drift %+.1f forward %+.1f right kt' % (gwt, a.kt, a.ft, *a.drift))
    for held in a.pickup:
        rows, said = fly(exe, a.config, dict(kg=gwt, rho=rho, bc=bc, com=cg, ft=a.ft, pose=a.pose, secs=a.secs, fps=a.fps, hitpoints=hitpoints(), pickup=held))
        for line in said:
            print('  ' + line)
        ground = a.ft - 1.0
        after = [o for o in rows if o['t'] >= held]
        climb = lambda i: (after[i]['ft'] - after[i - 1]['ft']) * 600.0
        top = max(range(len(after)), key=lambda i: after[i]['ft'])
        print('key %4.2f s: let go at %4.1f ft off the ground | top %4.1f | then lowest %4.1f | at the end %4.1f | sinks %4.0f ft/min | nose %4.1f deg round, pitch %4.1f bank %4.1f, slides %4.1f ft' % (
            held, after[0]['ft'] - ground, after[top]['ft'] - ground, min(o['ft'] for o in after[top:]) - ground, after[-1]['ft'] - ground,
            max([0.0] + [-climb(i) for i in range(1, len(after))]), max(abs((o['hdg'] + 180.0) % 360.0 - 180.0) for o in rows),
            max(abs(o['pitch'] - rows[0]['pitch']) for o in rows), max(abs(o['bank'] - rows[0]['bank']) for o in rows),
            max(math.hypot(o['east'], o['north']) for o in rows) * 3.28084))
        for o in rows:
            if abs(o['t'] / a.step - round(o['t'] / a.step)) < 1e-6 and a.step < a.secs:
                print('  %5.1f %5.1f ft off | lever %.3f pedal %+.2f | pitch %+5.1f bank %+5.1f hdg %5.1f Nr %.3f' % (o['t'], o['ft'] - ground, o['coll'], o['pedal'], o['pitch'], o['bank'], o['hdg'], o['nr']))
    for key in a.turn:
        side, held = -1.0 if key[0] == 'L' else 1.0, float(key[2:])
        rows, said = fly(exe, a.config, dict(kg=gwt, rho=rho, bc=bc, com=cg, ft=a.ft, pose=a.pose, secs=a.secs, fps=a.fps, hitpoints=hitpoints(), turn=(side, held)))
        for line in said:
            print('  ' + line)
        gone, was = [0.0], rows[0]['hdg']
        for o in rows[1:]:
            gone.append(gone[-1] + (o['hdg'] - was + 180.0) % 360.0 - 180.0)
            was = o['hdg']
        after = [i for i, o in enumerate(rows) if o['t'] >= held]
        still = next((rows[i]['t'] - held for i in after if all(abs(rows[k]['yaw']) < 1.0 for k in after if k >= i)), None)
        print('%-6s most %5.1f deg/s | let go at %6.1f deg, still %s later at %6.1f, went to %6.1f | torque %3.0f to %3.0f%% | height %+5.1f to %+5.1f ft | foot %+.2f to %+.2f' % (
            key, max(side * o['yaw'] for o in rows), gone[after[0]], 'never' if still is None else '%4.1f s' % still, gone[-1], max(gone, key=lambda g: side * g),
            100.0 * min(o['tq'] for o in rows), 100.0 * max(o['tq'] for o in rows), min(o['ft'] for o in rows) - rows[0]['ft'], max(o['ft'] for o in rows) - rows[0]['ft'],
            min(o['pedal'] for o in rows), max(o['pedal'] for o in rows)))
        for o, g in zip(rows, gone):
            if abs(o['t'] / a.step - round(o['t'] / a.step)) < 1e-6 and a.step < a.secs:
                print('  %5.1f yaw %+6.1f at %+7.1f | foot %+.2f lever %.3f torque %5.1f%% room %+.2f | %+5.1f ft' % (
                    o['t'], o['yaw'], g, o['pedal'], o['coll'], 100.0 * o['tq'], o['room'], o['ft'] - rows[0]['ft']))
    for s in [] if a.pickup or a.turn else a.hold:
        given = dict(kg=gwt, rho=rho, bc=bc, com=cg, kt=a.kt, ft=a.ft, pose=a.pose, drift=a.drift, trimoff=a.trim_off, secs=a.secs, fps=a.fps, hitpoints=hitpoints())
        for names, text in ((('posPitch', 'posRoll'), s), (('attPitch', 'attRoll'), a.att)):
            for k, v in zip(names, (text.split('/') + ['pack'])[:2]):
                if v not in ('', 'pack'):
                    given[k] = v
        if a.sas != 'pack':
            given['sasPitch'] = a.sas
        rows, said = fly(exe, a.config, given)
        for line in said:
            print('  ' + line)
        if not rows or not rows[0]['on']:
            print('%-56s the hold did not engage' % s)
            continue
        print('%-56s %s' % (s, summary(rows, 0.1)))
        for o in rows:
            if abs(o['t'] / a.step - round(o['t'] / a.step)) < 1e-6 and a.step < a.secs:
                print('  %5.1f %s %4.1f kt | pitch %+5.1f bank %+5.1f hdg %5.1f | off east %+6.1f north %+6.1f m | hold %+.3f %+.3f sas %+.3f %+.3f | stick %+.2f %+.2f pedal %+.2f | %4.0f ft Nr %.3f' % (
                    o['t'], MODES[int(o['mode'])], o['kt'], o['pitch'], o['bank'], o['hdg'], o['east'], o['north'], o['holdP'], o['holdR'], o['sasP'], o['sasR'],
                    o['stickP'], o['stickR'], o['pedal'], o['ft'], o['nr']))
