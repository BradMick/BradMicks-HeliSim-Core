"""The vector math the rig shares, and the aircraft's control mixing: fn_mathVectorRotate, fn_mathVectorRotateAroundAxis,
fn_fmcVariables (ControlMixing) and fn_fmcControlMixing. rotor.py and airframe.py use it. It is not run by itself.

If this file and the SQF ever disagree, the SQF is right and this file is the bug.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import


# ---------------------------------------------------------------------------------------------
# Math - fn_mathVectorRotate, fn_mathVectorRotateAroundAxis
# ---------------------------------------------------------------------------------------------

def _sin(d): return math.sin(math.radians(d))
def _cos(d): return math.cos(math.radians(d))


def math_vector_rotate(v, p, r, y):
    sinP, sinY, sinR = _sin(p), _sin(y), _sin(r)
    cosP, cosY, cosR = _cos(p), _cos(y), _cos(r)
    m = [[cosR * cosY + sinR * sinP * sinY, -cosR * sinY + sinR * sinP * cosY, sinR * cosP],
         [cosP * sinY, cosP * cosY, -sinP],
         [-sinR * cosY + cosR * sinP * sinY, sinR * sinY + cosR * sinP * cosY, cosR * cosP]]
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def math_vector_rotate_around_axis(v, a, ang):
    s, c = _sin(ang), _cos(ang)
    dot = v[0] * a[0] + v[1] * a[1] + v[2] * a[2]
    cross = [v[1] * a[2] - v[2] * a[1], v[2] * a[0] - v[0] * a[2], v[0] * a[1] - v[1] * a[0]]
    return [v[i] * c + cross[i] * s + a[i] * dot * (1 - c) for i in range(3)]


def _add(a, b): return [a[i] + b[i] for i in range(3)]
def _sub(a, b): return [a[i] - b[i] for i in range(3)]
def _mul(a, k): return [a[i] * k for i in range(3)]
def _dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def _cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


# ---------------------------------------------------------------------------------------------
# fn_fmcVariables (ControlMixing), fn_fmcControlMixing
# ---------------------------------------------------------------------------------------------

MIX_TARGETS = ['pitch', 'roll', 'yaw', 'collective']


def control_mixes():
    """fn_fmcVariables - the pack's ControlMixing, read once. A mix with no table or an unknown
    source or target is skipped."""
    out = []
    for name, m in E.parse_hpp(E.AH64_CONFIG + '\\helisim_flightControls.hpp').get('ControlMixing', {}).items():
        if not isinstance(m, dict):
            continue
        target, source = str(m.get('target', '')).lower(), str(m.get('source', '')).lower()
        if target in MIX_TARGETS and source in ('collective', 'pedal') and m.get('table'):
            out.append(dict(name=name, source=source, target=MIX_TARGETS.index(target), table=m['table'],
                            airspeed=m.get('airspeed', []), gate=m.get('gate', [])))
        else:
            print('[BMKHS] MIXING CONFIG ERROR: %s needs source, target and table[]. Skipped.' % name, file=sys.stderr)
    return out


def fmc_control_mixing(mixes, coll, pedal, kts):
    """fn_fmcControlMixing - the added travel [pitch, roll, yaw, collective], from the collective the
    rotor gets (0..1), the pilot's pedal over its trim and the airspeed (kt). A pedal mix reads the
    pedal, before any mix. The rig has no systems: a gated mix counts as open - its FMC channel on,
    its bus powered."""
    out = [0.0, 0.0, 0.0, 0.0]
    for m in mixes:
        add = E.math_linear_interp(m['table'], pedal if m['source'] == 'pedal' else coll)[1]
        if m['airspeed']:
            add *= E.math_linear_interp(m['airspeed'], kts)[1]
        out[m['target']] += add
    return out
