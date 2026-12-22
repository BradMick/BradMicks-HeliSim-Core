"""The tuning loop (docs/TUNING_LOOP_PLAN.md, section 5): the guide's tools in turn on the pack's own files, each step writing
the pack and logging every write, the diagnosis read again after each, until a full pass changes nothing.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/tuneloop.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from 20 --log <file>

    step 2  cyclic                     ratefit.py
    step 3  pitch axis                 axisfit.py --step 3
    step 4  main rotor and front drag  rotortables.py, then axisfit.py --step 4 (drag_trim.py's rows on top)
    step 5  side axis                  axisfit.py --step 5 (sidefit.py's rows on top)
    step 6  yaw axis                   tailfit.py, then axisfit.py --step 6

Each tool runs as its own process, so it reads the pack as the last one wrote it; every write goes to --log, and so does each
step's end. After each step diagnose.py reads every target (its report and detail beside the log, <log>.step<n>.<run>.txt),
and the step ends on one of:

    CONTINUE        every check that passed before still passes, and none of the step's own misses is left
    GO BACK to n    a check that passed has moved past its tolerance: back to the earliest step owning one
    STOPPED         the step's own numbers still miss after it: named, with what its tools said, and the loop goes on to the
                    next step

It is DONE when a full pass from step 2 to step 6 goes back nowhere; the misses its STOPPED steps left are listed at the end.
It is STUCK when the same step sends the loop back to the same step twice: it stops and prints both. Nothing is run again
hoping for another result. Exit 0 only when DONE with nothing STOPPED.
"""
import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
STEPS = {2: 'cyclic', 3: 'pitch axis', 4: 'main rotor and front drag', 5: 'side axis', 6: 'yaw axis'}
RUNS_MAX = 40  # the most steps one loop runs; past it, it is STOPPED

_START = time.time()


def say(log, msg):
    """A line on the screen and in the log, with the time since the loop started."""
    line = '[%5.0f s] loop: %s' % (time.time() - _START, msg)
    print(line, flush=True)
    with open(log, 'a', encoding='utf-8', newline='\n') as f:
        f.write('%s  %s\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), line))


def tool(a, name, *extra):
    """One tool, its output to the screen as it goes. (exit code, what it said was wrong: its problem lines, and any line
    saying nothing was written)."""
    cmd = [sys.executable, '-u', os.path.join(HERE, name), '--targets', a.targets, '--wings-level-from', '%g' % a.wings_level_from,
           '--log', a.log] + list(extra)
    say(a.log, 'running %s' % ' '.join([name] + list(extra)))
    said, problems, stopped = [], False, False
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
    for line in p.stdout:
        print(line, end='', flush=True)
        problems = problems or 'PROBLEM' in line
        stopped = line.startswith('STOPPED') or (stopped and line.startswith(' '))
        if (problems and line.startswith('  - ')) or stopped or 'Nothing written' in line or line.startswith('Traceback'):
            said.append(line.strip())
    code = p.wait()
    say(a.log, '%s exit %d' % (name, code))
    return code, said


def step_tools(a, n):
    """The step's tools, in order: [(name, exit code, what it said was wrong)]."""
    plan = {2: [('ratefit.py',)], 3: [('axisfit.py', '--step', '3')], 4: [('rotortables.py',), ('axisfit.py', '--step', '4')],
            5: [('axisfit.py', '--step', '5')], 6: [('tailfit.py',), ('axisfit.py', '--step', '6')]}[n]
    return [(' '.join(t),) + tool(a, *t) for t in plan]


def diagnose(a, tag):
    """diagnose.py on the pack as it is: its --json, read."""
    base = '%s.%s' % (a.log, tag)
    cmd = [sys.executable, '-u', os.path.join(HERE, 'diagnose.py'), '--targets', a.targets, '--wings-level-from',
           '%g' % a.wings_level_from, '--out', base + '.txt', '--json', base + '.json']
    say(a.log, 'diagnosis %s' % tag)
    if subprocess.call(cmd) != 0:
        raise SystemExit('diagnose.py did not finish: see above')
    with open(base + '.json', encoding='utf-8') as f:
        return json.load(f)


def key(m):
    return (m['where'].strip(), m['what'])


def value(m, k):
    return m['fmt'] % m[k] if isinstance(m[k], (int, float)) else m[k]


def mine(d, n):
    """The misses and the speeds that do not trim that step n owns."""
    return ([m for m in d['misses'] if m['step'] == n], [kt for kt, s in d['open'].items() if s == n])


def judge(before, after, n):
    """('CONTINUE' | 'GO BACK' | 'STOPPED', step to go to, the lines that say why)."""
    was = {key(m) for m in before['misses']}
    trimmed = {'%g' % kt for kt in before['trims']}
    broken = [m for m in after['misses'] if key(m) not in was and (m['kt'] is None or '%g' % m['kt'] in trimmed)]
    lost = [kt for kt in after['open'] if kt in trimmed]
    why = ['%s %s moved past its tolerance: %s for %s, owned by step %d' % (m['where'].strip(), m['what'], value(m, 'got'),
                                                                            value(m, 'want'), m['step']) for m in broken] + ['%s kt no longer trims, owned by step %d' % (kt, after['open'][kt]) for kt in lost]
    owners = [m['step'] for m in broken] + [after['open'][kt] for kt in lost]
    back = [s for s in owners if s < n]
    if back:
        return 'GO BACK', min(back), why
    left, open_ = mine(after, n)
    if left or open_:
        return 'STOPPED', n + 1, why + ['%s %s: %s for %s' % (m['where'].strip(), m['what'], value(m, 'got'), value(m, 'want')) for m in left] + \
            ['%s kt does not trim' % kt for kt in open_]
    return 'CONTINUE', n + 1, why


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--targets', required=True)
    ap.add_argument('--wings-level-from', type=float, default=40.0)
    ap.add_argument('--log', required=True, help='the file every write to the pack, and each step\'s end, is logged to')
    a = ap.parse_args()
    if 'BMKHS_CONFIG' not in os.environ:
        raise SystemExit('Set BMKHS_CONFIG to the pack\'s config\\bmkhs_config')
    a.log = os.path.abspath(a.log)
    say(a.log, 'start, pack %s, targets %s' % (os.environ['BMKHS_CONFIG'], a.targets))
    d = diagnose(a, 'start')
    n, runs, clean, sent, stopped = 2, 0, True, {}, {}
    while True:
        if n > 6:
            if clean:
                say(a.log, 'DONE: a full pass from step 2 to step 6 went back nowhere')
                if not stopped:
                    return 0
                say(a.log, 'the misses its STOPPED steps left:')
                for s, lines in sorted(stopped.items()):
                    say(a.log, '  step %d, %s:%s' % (s, STEPS[s], ''.join('\n      ' + w for w in lines)))
                return 1
            say(a.log, 'the pass went back: another full pass from step 2')
            n, clean, stopped = 2, True, {}
        runs += 1
        if runs > RUNS_MAX:
            say(a.log, 'STOPPED: %d steps run and not done' % RUNS_MAX)
            return 1
        say(a.log, 'step %d, %s' % (n, STEPS[n]))
        ran = step_tools(a, n)
        after = diagnose(a, 'step%d.%d' % (n, runs))
        state, to, why = judge(d, after, n)
        for w in why:
            say(a.log, '  ' + w)
        if state == 'STOPPED':
            say(a.log, 'step %d STOPPED, on to the next step. Its tools:' % n)
            for name, code, said in ran:
                say(a.log, '  %s exit %d%s' % (name, code, ''.join('\n      ' + s for s in said)))
            stopped[n] = why
        elif state == 'GO BACK':
            sent[(n, to)] = sent.get((n, to), 0) + 1
            if sent[(n, to)] >= 2:
                say(a.log, 'STUCK: step %d has sent the loop back to step %d twice' % (n, to))
                return 1
            say(a.log, 'step %d: GO BACK to step %d' % (n, to))
            clean = False
        else:
            say(a.log, 'step %d: CONTINUE' % n)
        d, n = after, to


if __name__ == '__main__':
    sys.exit(main())
