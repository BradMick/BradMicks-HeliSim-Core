"""An airfoil's lift and drag at every angle and Mach, from its shape alone. This is the generator; airfoil.html beside it is the window on it.

Run it:  python python/dev/airfoilmaker.py                      opens the page: put an airfoil in, by NACA number or coordinates
         python python/dev/airfoilmaker.py --check              the sections there is wind tunnel data for, beside it
         python python/dev/airfoilmaker.py --naca 23012         one section printed, no page
With BMKHS_CONFIG set to a pack's config\\bmkhs_config the page can lay any of the pack's sections beside what was made, and start from one.
The page also changes a table, made, the pack's or pasted: the lift or drag taken from another, set, added to or scaled. It writes to no pack.
The page is served to this computer alone and the program ends a few minutes after the page is closed.

    to the stall   the air round the shape without friction, a vortex sheet on its surface (XFOIL's way, Drela 1989), then the layer next to the skin
                   followed back from the nose on both sides: laminar by Thwaites, its turn to turbulent by Michel, turbulent by Head. Where it lets
                   go sets the lift left, by a fall set on measured stalls. Drag is Squire and Young's and what the separated air adds
    past it        from about 30 deg any section is a board held to the wind: set on the NACA 0012 as measured, Sheldahl and Klimas, SAND80-2114
    Mach           as airfoiltable.py has it: the slope by Prandtl and Glauert, the most lift by its MAX_LIFT, the drag's rise by Korn and Lock

SLOPE, LET_GO and FALL are set on the most lift of the 0012 and 0015 at 2 and 5 million, the 23012 and the packs' NACA 4418: one setting for all of them. Trust it least at the stall itself, and past 30 deg for high Mach and strong camber.
"""
import argparse
import json
import math
import os
import re
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import airfoiltable as T  # noqa: E402
import hpp as H  # noqa: E402

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'airfoil.html')
MACH = [0.3, 0.5, 0.6, 0.7, 0.8]
SIDE = 70  # points on each side of the shape
SLOPE = 0.925  # the lift's slope friction leaves, of the frictionless one
LET_GO = 3.5  # Head's H1 where the turbulent layer comes off
FALL = 8  # how fast the lift goes as it comes off from the back: ((1 + the root of what still holds) / 2) to this
HALF = 0.5  # deg, the curves' own step

#{deg, CL, CD}. Sheldahl and Klimas, SAND80-2114, table 2, Re 2 million, PDF pages 25 and 26: to 27 deg their calculation and measurement together, from 30 measured
SANDIA_0012 = [[0, 0, .0064], [2, .22, .0066], [4, .44, .0073], [6, .66, .009], [8, .88, .0105], [10, 1.0727, .0128], [12, 1.2072, .0155], [13, 1.2169, .0172],
               [14, 1.1614, .0191], [15, 1.0478, .0213], [16, .9221, .0237], [18, .7163, .252], [20, .7269, .297], [22, .7981, .344], [25, .9352, .42],
               [30, .915, .57], [35, 1.02, .745], [40, 1.075, .92], [45, 1.085, 1.075], [50, 1.04, 1.215], [55, .965, 1.345], [60, .875, 1.47],
               [65, .765, 1.575], [70, .65, 1.665], [75, .515, 1.735], [80, .37, 1.78], [85, .22, 1.8], [90, .07, 1.8], [95, -.07, 1.78], [100, -.22, 1.75],
               [105, -.37, 1.7], [110, -.51, 1.635], [115, -.625, 1.555], [120, -.735, 1.465], [125, -.84, 1.35], [130, -.91, 1.225], [135, -.945, 1.085],
               [140, -.945, .925], [145, -.91, .755], [150, -.85, .575], [155, -.74, .42], [160, -.66, .32], [165, -.675, .23], [170, -.85, .14],
               [175, -.69, .055], [180, 0, .025]]
SANDIA_0015 = [[0, 0, .007], [2, .22, .0072], [4, .44, .0078], [6, .66, .009], [8, .88, .0108], [10, 1.0433, .0133], [12, 1.1667, .0161], [13, 1.1948, .0177],
               [14, 1.1962, .0195], [16, 1.1356, .0237], [17, 1.0921, .0261], [18, 1.0510, .0288], [20, .9954, .282], [22, .9827, .329], [25, 1.0317, .405],
               [30, .855, .57], [35, .98, .745], [40, 1.035, .92], [45, 1.05, 1.075], [50, 1.02, 1.215], [55, .955, 1.345], [60, .875, 1.47], [65, .76, 1.575],
               [70, .63, 1.665], [75, .5, 1.735], [80, .365, 1.78], [85, .23, 1.8], [90, .09, 1.8], [95, -.05, 1.78], [100, -.185, 1.75], [105, -.32, 1.7],
               [110, -.45, 1.635], [115, -.575, 1.555], [120, -.67, 1.465], [125, -.76, 1.35], [130, -.85, 1.225], [135, -.93, 1.085], [140, -.98, .925],
               [145, -.9, .755], [150, -.77, .575], [155, -.67, .42], [160, -.635, .32], [165, -.68, .23], [170, -.85, .14], [175, -.66, .055], [180, 0, .025]]
SEEN = {'0015': (sorted([[-a, -l, d] for a, l, d in SANDIA_0015 if a] + SANDIA_0015), 'Sheldahl and Klimas, SAND80-2114, table 3, Reynolds number 2 million'),
        '0012': (sorted([[-a, -l, d] for a, l, d in SANDIA_0012 if a] + SANDIA_0012), 'Sheldahl and Klimas, SAND80-2114, Reynolds number 2 million'),
        '23012': ([r for r in T.NACA_23012 if r[0] >= -4], 'NACA Report 530, table VIII')}

rad = math.radians


# ---------------------------------------------------------------------------------------------
# The shape: [x, y] from the trailing edge over the top to the nose and back
# ---------------------------------------------------------------------------------------------

def naca(code):
    t = int(code[-2:]) / 100.0
    if not t:
        raise ValueError('The last two digits are its thickness: they cannot be 00')
    if len(code) == 5:
        lines = {'1': (.058, 361.4), '2': (.126, 51.64), '3': (.2025, 15.957), '4': (.29, 6.643), '5': (.391, 3.23)}
        if code[1] not in lines or code[2] != '0':
            raise ValueError('Five digit sections here are the 210 to 250 lines, such as 23012')
        (r, k), q = lines[code[1]], int(code[0]) / 2.0
        yc = lambda x: q * (k / 6 * (x ** 3 - 3 * r * x * x + r * r * (3 - r) * x) if x < r else k * r ** 3 / 6 * (1 - x))
        dy = lambda x: q * (k / 6 * (3 * x * x - 6 * r * x + r * r * (3 - r)) if x < r else -k * r ** 3 / 6)
    else:
        m, p = int(code[0]) / 100.0, int(code[1]) / 10.0
        if m and not p:
            raise ValueError('A cambered four digit section needs its second digit, such as 2412')
        yc = lambda x: 0.0 if not m else m / p ** 2 * (2 * p * x - x * x) if x < p else m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * x - x * x)
        dy = lambda x: 0.0 if not m else 2 * m / p ** 2 * (p - x) if x < p else 2 * m / (1 - p) ** 2 * (p - x)
    up, low = [], []
    for i in range(SIDE + 1):
        x = 0.5 * (1 - math.cos(math.pi * i / SIDE))
        a, h = math.atan(dy(x)), 5 * t * (.2969 * math.sqrt(x) - .126 * x - .3516 * x * x + .2843 * x ** 3 - .1036 * x ** 4)
        up.append([x - h * math.sin(a), yc(x) + h * math.cos(a)])
        low.append([x + h * math.sin(a), yc(x) - h * math.cos(a)])
    return up[::-1] + low[1:]


def pasted(text):
    """A shape from its coordinates, one x and y to a line: turned level, one chord long, closed at the trailing edge."""
    points = []
    for line in text.splitlines():
        try:
            v = [float(w) for w in re.split(r'[\s,;]+', line.strip()) if w]
        except ValueError:
            continue
        if len(v) >= 2 and abs(v[0]) <= 2 and abs(v[1]) <= 1:
            points.append(v[:2])
    if len(points) < 15:
        raise ValueError('That is %d points: paste 15 or more, x and y to a line' % len(points))
    nose = min(points)
    tx, ty = (points[0][0] + points[-1][0]) / 2, (points[0][1] + points[-1][1]) / 2
    if abs(points[0][0] - tx) > 0.05 or tx - nose[0] < 0.3:
        raise ValueError('Start at the trailing edge, go over the top to the nose, and back along the bottom')
    c, a = math.hypot(tx - nose[0], ty - nose[1]), math.atan2(ty - nose[1], tx - nose[0])
    q = [[((x - nose[0]) * math.cos(a) + (y - nose[1]) * math.sin(a)) / c, ((y - nose[1]) * math.cos(a) - (x - nose[0]) * math.sin(a)) / c] for x, y in points]
    k = q.index(min(q))
    if not 2 < k < len(q) - 3:
        raise ValueError('The nose is at one end: give both sides, the top first')
    if sum(p[1] for p in q[:k]) / k < sum(p[1] for p in q[k + 1:]) / (len(q) - k - 1):
        q.reverse()
        k = len(q) - 1 - k
    gap, mid = (q[0][1] - q[-1][1]) / 2, (q[0][1] + q[-1][1]) / 2
    q = [[x, y - (1 if i <= k else -1) * gap * max(x, 0.0)] for i, (x, y) in enumerate(q)]
    q[0], q[-1] = [1.0, mid], [1.0, mid]
    q = [p for i, p in enumerate(q) if not i or math.hypot(p[0] - q[i - 1][0], p[1] - q[i - 1][1]) > 1e-6]
    s = [0.0]
    for p, r in zip(q, q[1:]):
        s.append(s[-1] + math.hypot(r[0] - p[0], r[1] - p[1]))
    curves = [spline(s, [p[j] for p in q]) for j in (0, 1)]
    at = s[q.index(min(q))]
    steps = [at * .5 * (1 - math.cos(math.pi * i / SIDE)) for i in range(SIDE + 1)]
    steps += [at + (s[-1] - at) * .5 * (1 - math.cos(math.pi * i / SIDE)) for i in range(1, SIDE + 1)]
    return [[f(v) for f in curves] for v in steps]


def spline(s, y):
    """The smooth curve through y at s (a natural cubic)."""
    n = len(s)
    b, d, m = [0.0] * n, [0.0] * n, [0.0] * n
    for i in range(1, n - 1):
        h0, h1 = s[i] - s[i - 1], s[i + 1] - s[i]
        w = 2 * (h0 + h1) - h0 * b[i - 1]
        b[i], d[i] = h1 / w, (6 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0) - h0 * d[i - 1]) / w
    for i in range(n - 2, 0, -1):
        m[i] = d[i] - b[i] * m[i + 1]

    def at(v):
        i = next((k for k in range(1, n) if v <= s[k]), n - 1)
        h = s[i] - s[i - 1]
        p, q = (s[i] - v) / h, (v - s[i - 1]) / h
        return p * y[i - 1] + q * y[i] + ((p ** 3 - p) * m[i - 1] + (q ** 3 - q) * m[i]) * h * h / 6
    return at


# ---------------------------------------------------------------------------------------------
# To the stall
# ---------------------------------------------------------------------------------------------

def frictionless(shape):
    """at(deg) -> (the air's speed at each point of the shape, CL), the free stream's 1."""
    n, rows, c = len(shape), [], 1 / (4 * math.pi)
    sides = []
    for (xo, yo), (xp, yp) in zip(shape, shape[1:]):
        length = math.hypot(xp - xo, yp - yo)
        sides.append((xo, yo, xp, yp, (xp - xo) / length, (yp - yo) / length, length))
    for i in range(n - 1):
        px, py = shape[i]
        row = [0.0] * (n + 3)
        for j, (xo, yo, xp, yp, sx, sy, _) in enumerate(sides):
            a, b, d, e = px - xo, py - yo, px - xp, py - yp
            x1, x2, y = sx * a + sy * b, sx * d + sy * e, sx * b - sy * a
            r1, r2 = a * a + b * b, d * d + e * e
            g1, t1 = (0.0, 0.0) if r1 < 1e-20 else (math.log(r1), math.atan2(x1, y))
            g2, t2 = (0.0, 0.0) if r2 < 1e-20 else (math.log(r2), math.atan2(x2, y))
            flat = .5 * x1 * g1 - .5 * x2 * g2 + x2 - x1 + y * (t1 - t2)
            slope = ((x1 + x2) * flat + .5 * (r2 * g2 - r1 * g1 + x1 * x1 - x2 * x2)) / (x1 - x2)
            row[j + 1] += c * (flat + slope)
            row[j] += c * (flat - slope)
        row[n], row[n + 1], row[n + 2] = -1.0, -py, px
        rows.append(row)
    #The trailing edge: its speed carried on evenly from both sides, and the air leaving it cleanly
    end = [0.0] * (n + 3)
    for k, v in ((0, 1.0), (1, -2.0), (2, 1.0), (n - 3, -1.0), (n - 2, 2.0), (n - 1, -1.0)):
        end[k] += v
    leave = [0.0] * (n + 3)
    leave[0] = leave[n - 1] = 1.0
    rows += [end, leave]
    size = n + 1
    for k in range(size):
        m = max(range(k, size), key=lambda i: abs(rows[i][k]))
        rows[k], rows[m] = rows[m], rows[k]
        top = rows[k]
        if abs(top[k]) < 1e-13:
            raise ValueError('The shape could not be solved: check the coordinates')
        tail = top[k:]
        for i in range(k + 1, size):
            f = rows[i][k] / top[k]
            if f:
                rows[i][k:] = [v - f * w for v, w in zip(rows[i][k:], tail)]
    found = []
    for q in (0, 1):
        v = [0.0] * size
        for k in range(size - 1, -1, -1):
            v[k] = (rows[k][size + q] - sum(rows[k][j] * v[j] for j in range(k + 1, size))) / rows[k][k]
        found.append(v[:n])
    circulation = lambda v: sum((v[i] + v[i + 1]) * s[6] for i, s in enumerate(sides))
    way = 1.0 if circulation(found[1]) > 0 else -1.0

    def at(deg):
        ca, sa = way * math.cos(rad(deg)), way * math.sin(rad(deg))
        v = [ca * p + sa * q for p, q in zip(*found)]
        return v, circulation(v)
    return at


def skin(s, speed, x, re_):
    """The layer next to the skin along one side from where the air parts. (where it comes off, x of the chord, 1 if it does not; its drag)."""
    nu, grown, theta, turbulent, shape, h1 = 1 / re_, 0.0, 0.0, False, 1.4, 0.0
    entrain = lambda h: 3.3 + .8234 * (h - 1.1) ** -1.287 if h <= 1.6 else 3.3 + 1.5501 * (h - .6778) ** -3.064
    for i in range(1, len(s)):
        ds, a, b = s[i] - s[i - 1], max(speed[i - 1], 1e-6), max(speed[i], 1e-6)
        du = (b - a) / ds
        if not turbulent:
            grown += ds * (a ** 5 + 4 * ((a + b) / 2) ** 5 + b ** 5) / 6
            theta = math.sqrt(max(.45 * nu * grown / b ** 6, 1e-16))
            rx, rt = max(b * s[i] / nu, 1.0), b * theta / nu
            if theta * theta / nu * du < -.09 or rt > 1.174 * (1 + 22400 / rx) * rx ** .46:
                turbulent, shape, h1 = True, 1.4, entrain(1.4)
            continue
        m = 6
        for k in range(m):
            u, h = a + (b - a) * (k + .5) / m, ds / m
            rt = max(u * theta / nu, 50.0)
            drag = .246 * 10 ** (-.678 * shape) * rt ** -.268
            new = theta + h * (drag / 2 - (shape + 2) * theta / u * du)
            pulled = .0306 * max(h1 - 3, .01) ** -.6169
            h1 = (h1 * theta * (a + (b - a) * k / m) + h * u * pulled) / (new * (a + (b - a) * (k + 1) / m))
            theta = new
            if h1 < LET_GO:
                return min(max(x[i - 1] + (x[i] - x[i - 1]) * (k + 1) / m, 0.0), 1.0), 2 * theta * b ** 3.7
            shape = 1.1 + .86 * (h1 - 3.3) ** -.777 if h1 >= 5.3 else .6778 + 1.1538 * (h1 - 3.3) ** -.326
    return 1.0, 2 * theta * max(speed[-1], .5) ** (((shape if turbulent else 2.6) + 5) / 2)


def both_sides(shape, speed, re_):
    """skin() over the top and along the bottom, from where the air parts at the nose."""
    n, nose = len(shape), shape.index(min(shape))
    k = min((i for i in range(4, n - 3) if speed[i - 1] * speed[i] <= 0), key=lambda i: abs(i - nose), default=nose)
    t = speed[k - 1] / ((speed[k - 1] - speed[k]) or 1.0)
    start = [shape[k - 1][j] + t * (shape[k][j] - shape[k - 1][j]) for j in (0, 1)]
    out = []
    for ids in (range(k - 1, -1, -1), range(k, n)):
        s, u, x, last = [0.0], [0.0], [start[0]], start
        for i in ids:
            s.append(s[-1] + math.hypot(shape[i][0] - last[0], shape[i][1] - last[1]) + 1e-9)
            u.append(abs(speed[i]))
            x.append(shape[i][0])
            last = shape[i]
        out.append(skin(s, u, x, re_))
    return out


def to_stall(shape, re_):
    """({deg, CL, CD} to past the stall each way, the angle of no lift, {way: (the most lift, its angle)})."""
    at = frictionless(shape)
    low, high = -15.0, 15.0
    for _ in range(50):
        mid = (low + high) / 2
        low, high = (low, mid) if at(mid)[1] > 0 else (mid, high)
    zero, rows, ends = (low + high) / 2, [], {}
    start = round(zero / HALF) * HALF
    for way in (1, -1):
        held, most, where, k = 1.0, 0.0, zero, 0 if way > 0 else 1
        while True:
            a = start + way * k * HALF
            speed, full = at(a)
            layers = both_sides(shape, speed, re_)
            held = min(held, layers[0 if full >= 0 else 1][0])
            full *= SLOPE
            off, root = rad(a - zero), math.sqrt(held)
            normal, pull = full * ((1 + root) / 2) ** 2, full * root * math.tan(off)
            cl = full * ((1 + root) / 2) ** FALL
            cd = layers[0][1] + layers[1][1] + max(normal * math.sin(off) - pull * math.cos(off), 0.0)
            rows.append([a, cl, cd])
            if abs(cl) > most:
                most, where = abs(cl), a
            k += 1
            if abs(a) >= 24 or (k > 8 and abs(a - where) >= 2.5 and abs(cl) < .985 * most):
                break
        ends[way] = (most, where)
    return sorted(rows), zero, ends


# ---------------------------------------------------------------------------------------------
# Past it, and by Mach
# ---------------------------------------------------------------------------------------------

#The lift over the board's, flying tail first: deg short of 180
TAIL_FIRST = [[0, 0.0], [5, -.52], [10, -.515], [15, -.185], [20, -.03], [25, 0.0]]
DRAG_GONE, MACH_GONE = 5.0, 90.0  # deg past its most lift where a section's own drag is the board's; and the deg Mach's extra drag lasts to
#The drop after the stall: a thin section lets go all at once from the nose, a thick one a little at a time from the back. {thickness, the share of its
#most lift left at the bottom}, from the 0012, the 23012 and the 0015 as measured; held outside them. The bottom is DROP deg past the most, and the
#lift is the board's BACK deg past it. By Mach 0.6 there is no drop: the blade tables have none, and there is no data
LEFT = [[0.12, 0.62], [0.15, 0.83]]
DROP, BACK = 5.0, 12.0


def board(aoa):
    """(CL, CD) of any section past its stall."""
    a = rad(abs(aoa))
    lift = 1.015 * math.sin(2 * a) + .07 * math.sin(a) + T.between(TAIL_FIRST, 180 - abs(aoa))
    return math.copysign(lift, lift * (1 if aoa >= 0 else -1)), .025 + 1.775 * math.sin(a) ** 2 + .18 * math.sin(2 * a) ** 2


class Section:
    def __init__(self, shape, re_, thick):
        self.thick = thick
        self.low, self.zero, self.ends = to_stall(shape, re_)
        self.lift, self.drag = [[r[0], r[1]] for r in self.low], [[r[0], r[2]] for r in self.low]
        self.design = T.between(self.lift, 0.0)

    def squeezed(self, way, mach):
        """(the share of the most lift this Mach keeps, and how much nearer no lift its angle is)."""
        if mach <= MACH[0]:
            return 1.0, 1.0
        kept = T.between(T.MAX_LIFT, mach)
        return kept, min(kept / math.sqrt((1 - MACH[0] ** 2) / (1 - mach * mach)), 1.0)

    def near(self, a, mach):
        """(CL, CD) up to the most lift."""
        off = a - self.zero
        kept, share = self.squeezed(1 if off >= 0 else -1, mach)
        at = self.zero + off / share
        lift, drag = kept * T.between(self.lift, at), T.between(self.drag, at)
        if mach > MACH[0]:
            drag += T.LOCK * max(mach - (T.KORN - self.thick - abs(lift - self.design) / 10 - T.CRITICAL_BELOW), 0.0) ** 4
        return lift, drag

    def at(self, a, mach):
        """(CL, CD) at any angle."""
        way, b = (-1 if a < 0 else 1), abs(a)
        peak = way * (self.zero + (self.ends[way][1] - self.zero) * self.squeezed(way, mach)[1])
        if b <= peak:
            return self.near(a, mach)
        lift, drag = self.near(way * peak, mach)
        left = lambda end, start=peak: .5 * (1 + math.cos(math.pi * min(max(b - start, 0.0) / (end - start), 1.0)))
        over = drag - board(peak)[1]
        hold = lambda v: board(way * max(v, 30.0))[0]
        sharp = max(min((.6 - mach) / .3, 1.0), 0.0)
        bottom = (1 - sharp) * hold(peak) + sharp * lift * T.between(LEFT, self.thick)
        if b <= peak + DROP:
            cl = bottom + (lift - bottom) * left(peak + DROP)
        else:
            cl = hold(b) + (bottom - hold(b)) * left(peak + BACK, peak + DROP)
        return (cl,
                board(b)[1] + over * left(MACH_GONE if over > 0 else peak + DRAG_GONE))

def pick(curve, n, count, even):
    """The rows, count of them at the most, that follow the curves best with straight lines between: the least miss that many can keep to, each
    line run on as far as it holds."""
    grid = [r for r in curve if not even or r[0] >= 0]
    full = [[v / 1.4 for v in r[1:1 + n]] + [v / T.between([[12, .5], [45, 1.3]], abs(r[0])) for v in r[1 + n:]] for r in grid]
    near = [1.0 if abs(r[0]) <= 45 else .8 for r in grid]
    middle, known = (0 if even else len(grid) // 2), {}

    def worst(p, q):
        if (p, q) not in known:
            steps = [(b - a) / (q - p) for a, b in zip(full[p], full[q])]
            known[(p, q)] = max((near[i] * max(abs(v - a - s * (i - p)) for v, a, s in zip(full[i], full[p], steps)) for i in range(p + 1, q)), default=0.0)
        return known[(p, q)]

    def rows(miss):
        on = [0]
        while on[-1] < len(grid) - 1:
            p = on[-1]
            stop, q = (middle if p < middle else len(grid) - 1), p + 1
            while q < stop and worst(p, q + 1) <= miss:
                q += 1
            on.append(q)
        return on
    low, high, best = 0.0, 1.0, rows(1.0)
    for _ in range(14):
        miss = (low + high) / 2
        on = rows(miss)
        if (2 * len(on) - 1 if even else len(on)) <= count:
            high, best = miss, on
        else:
            low = miss
    angles = [grid[i][0] for i in best]
    return [-a for a in angles[:0:-1]] + angles if even else angles

ROWS = 33  # past it each row more gains little


def fit(curve, table, n, low, high):
    """How far the table's straight lines are from the curves at the most, between two angles either way: (CL, CD)."""
    worst = lambda cols: max(abs(T.between([[r[0], r[c]] for r in table], q[0]) - q[c]) for c in cols for q in curve if low <= abs(q[0]) <= high)
    return worst(range(1, 1 + n)), worst(range(1 + n, 1 + 2 * n))


def make(code='', text='', re_=2e6, machs=None, count=ROWS):
    """Everything the page shows, for a NACA number or pasted coordinates."""
    machs = machs or MACH
    code = re.sub(r'(?i)naca|[\s-]', '', code)
    if not text.strip() and not re.fullmatch(r'\d{4,5}', code):
        raise ValueError('Give a four or five digit NACA number, such as 0012, 2412 or 23012, or paste coordinates')
    if not 1e5 <= re_ <= 3e7:
        raise ValueError('The Reynolds number is 100,000 to 30,000,000')
    if not 1 <= len(machs) <= 7 or sorted(set(machs)) != machs or machs[0] <= 0 or machs[-1] > .9:
        raise ValueError('Mach columns: up to seven, going up, to 0.9 at the most')
    if not 15 <= count <= 61:
        raise ValueError('Rows: 15 to 61')
    shape = pasted(text) if text.strip() else naca(code)
    thick = max(shape[SIDE - i][1] - shape[SIDE + i][1] for i in range(SIDE + 1))
    even = not text.strip() and len(code) == 4 and code[0] == '0'
    section, n = Section(shape, re_, thick), len(machs)

    def row(a):
        v = [section.at(a, m) for m in machs]
        return [a] + [round(p[0], 4) + 0.0 for p in v] + [round(p[1], 5) for p in v]
    curve = [row(k * HALF) for k in range(int(-180 / HALF), int(180 / HALF) + 1)]
    rows = set(pick(curve, n, count, even))
    table = [r for r in curve if r[0] in rows]
    seen = SEEN.get(code) if not text.strip() else None
    return {'name': 'Pasted airfoil' if text.strip() else 'NACA ' + code, 'mach': machs, 'table': table, 'curve': curve, 'fit': [fit(curve, table, n, 0, 45), fit(curve, table, n, 45, 180)], 'shape': shape,
            'thick': thick, 'zero': section.zero, 'most': section.ends[1][:2], 'least': section.ends[-1][:2], 'low': section.low,
            'seen': seen[0] if seen else None, 'from': seen[1] if seen else ''}


# ---------------------------------------------------------------------------------------------
# A table changed: {do, what, ...} steps on any table, in the order given
# ---------------------------------------------------------------------------------------------

STEEPEST = max((board(a / 2 + .5)[1] - board(a / 2)[1]) / .5 for a in range(180))  # a degree, the most a board's drag climbs by


def pack_table(text):
    """A section as a pack has it, pasted: {name, mach, table}."""
    try:
        got = H.parse_text(text)
    except Exception:
        got = {}
    #The whole class pasted, or what is inside it
    if 'table' not in got:
        got = next((v for v in got.values() if isinstance(v, dict) and 'table' in v), {})
    mach, table = got.get('mach', [0.0]), got.get('table')
    if not table or not all(isinstance(r, list) and len(r) == 1 + 2 * len(mach) for r in table):
        raise ValueError('Paste a pack\'s section: mach[] = {...}; and table[] = {...}; with a lift and a drag for each Mach')
    if any(b[0] <= a[0] for a, b in zip(table, table[1:])):
        raise ValueError('The pasted rows do not go up in angle')
    return {'name': str(got.get('name', 'Pasted table')), 'mach': mach, 'table': [[float(v) for v in r] for r in table]}


def mirrored(table, n):
    """Is the table the same both ways: a symmetric section's."""
    rows = {r[0]: r for r in table}
    return all(-a in rows and all(abs(r[i] + rows[-a][i]) < 1e-9 for i in range(1, 1 + n)) and r[1 + n:] == rows[-a][1 + n:] for a, r in rows.items() if abs(a) < 180)


def changed(mach, table, steps):
    """The table with the steps done to it. what is 'lift' or 'drag'; on a symmetric section both sides change together.

        take    from another table, its own mach and table, to an angle either way: between its rows and Machs by a line
        set     to a value, add by one, scale by one: from low to high deg, mach the column, None for all of them
    """
    n, out = len(mach), [[float(v) for v in r] for r in table]
    if not 1 <= n <= 7 or any(len(r) != 1 + 2 * n for r in out):
        raise ValueError('The table needs a lift and a drag for each Mach')

    def given(step, key):
        v = float(step[key])
        if not math.isfinite(v):
            raise ValueError('Not a number: ' + key)
        return v
    for step in steps:
        do, k = step.get('do'), {'lift': 0, 'drag': 1}[step.get('what')]
        if do == 'take':
            m, of = step['mach'], step['table']
            line = lambda pairs, x: T.between(pairs, x) if len(pairs) > 1 else pairs[0][1]
            for i, here in enumerate(mach):
                curve = [[r[0], line([[x, r[1 + k * len(m) + j]] for j, x in enumerate(m)], here)] for r in of]
                for r in out:
                    if abs(r[0]) <= given(step, 'to'):
                        r[1 + k * n + i] = line(curve, r[0])
            continue
        low, high, v = given(step, 'low'), given(step, 'high'), given(step, 'value')
        act = {'set': lambda was: v, 'add': lambda was: was + v, 'scale': lambda was: was * v}[do]
        even, rows = mirrored(out, n), {r[0]: r for r in out}
        on = [a for a in rows if low <= a <= high]
        if not on:
            raise ValueError('No row from %g to %g deg' % (low, high))
        for c in range(n) if step.get('mach') is None else [int(step['mach'])]:
            i = 1 + k * n + c
            for a in on:
                rows[a][i] = act(rows[a][i])
            for a in on:
                if even and -a in rows and -a not in on:
                    rows[-a][i] = rows[a][i] if k else -rows[a][i]
    for r, was in zip(out, table):
        for i in range(1, 1 + 2 * n):
            r[i] = round(r[i], 4 if i <= n else 5) + 0.0 if abs(r[i] - was[i]) > 1e-9 else float(was[i])
            if r[i] != was[i] and not (abs(r[i]) <= 3 if i <= n else 0 < r[i] <= 3):
                raise ValueError('At %g deg, Mach %g, the %s would be %g: %s' % (r[0], mach[(i - 1) % n], 'lift' if i <= n else 'drag', r[i], 'past 3' if r[i] > 0 else 'drag is over 0' if i > n else 'past -3'))
    return out


def warnings(mach, table):
    """Where the drag falls on its way up to 90 deg, and where it climbs faster than a board's ever does."""
    n, said = len(mach), []
    for way in ((1,) if mirrored(table, n) else (1, -1)):
        side = sorted((r for r in table if 0 <= r[0] * way <= 95), key=lambda r: abs(r[0]))
        for c, m in enumerate(mach):
            d = [(abs(r[0]), r[1 + n + c]) for r in side]
            #A cambered section has its least drag a few deg off 0: the fall to it is its own
            first, runs = 0, []
            while first + 1 < len(d) and d[first + 1][0] <= 3 and d[first + 1][1] <= d[first][1]:
                first += 1
            for (a, p), (b, q) in zip(d[first:], d[first + 1:]):
                kind = 'falls' if q < p - 1e-9 else 'jumps' if (q - p) / (b - a) > STEEPEST * 1.1 else None
                if kind and runs and runs[-1][0] == kind and runs[-1][3] == a:
                    runs[-1][3:] = [b, q]
                elif kind:
                    runs.append([kind, a, p, b, q])
            for kind, a, p, b, q in runs:
                said.append('Mach %g: drag %s from %.4f at %g deg to %.4f at %g' % (m, kind, p, way * a, q, way * b))
    return said


def check():
    """Every section there is data for, made and measured."""
    for code, (rows, source) in SEEN.items():
        made = make(code, re_=3e6 if len(code) == 5 else 2e6)
        up = [r for r in rows if 0 <= r[0] < 25]
        top = max(up, key=lambda r: r[1])
        print('NACA %s, against %s' % (code, source))
        print('  most lift %.2f at %g deg, measured %.2f at %g. No lift at %.1f deg' % (made['most'][0], made['most'][1], top[1], top[0], made['zero']))
        for a, cl, cd in up:
            print('  %5.1f  CL %6.3f %6.3f   CD %.4f %.4f' % (a, T.between([[r[0], r[1]] for r in made['curve']], a), cl, T.between([[r[0], r[1 + len(made['mach'])]] for r in made['curve']], a), cd))


# ---------------------------------------------------------------------------------------------
# The window
# ---------------------------------------------------------------------------------------------

def pack_sections():
    config = os.environ.get('BMKHS_CONFIG')
    path = os.path.join(config, T.FILE) if config else ''
    if not os.path.isfile(path):
        return {}
    return {s['name']: {'mach': s.get('mach', [0.0]), 'table': s['table']} for s in H.parse_hpp(path)['Airfoils'].values()}


class Window(BaseHTTPRequestHandler):
    last = time.time()

    def reply(self, body, kind='application/json', status=200):
        data = body.encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', kind + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        Window.last = time.time()
        if self.path == '/':
            with open(PAGE, encoding='utf-8') as f:
                self.reply(f.read(), 'text/html')
        elif self.path == '/pack':
            self.reply(json.dumps(pack_sections()))
        elif self.path == '/here':
            self.reply('{}')
        else:
            self.reply('{}', status=404)

    def do_POST(self):
        Window.last = time.time()
        try:
            #JSON alone: a page from anywhere else cannot send it here
            if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                raise ValueError('JSON only')
            q = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 2000000)))
            if self.path == '/change':
                table = changed(q['mach'], q['table'], q['steps'])
                got = {'table': table, 'warnings': warnings(q['mach'], table)}
            elif self.path == '/paste':
                got = pack_table(str(q.get('text', '')))
            else:
                got = make(str(q.get('code', '')), str(q.get('text', '')), float(q.get('re', 2e6)), [float(m) for m in q.get('mach', MACH)], int(q.get('rows', ROWS)))
            self.reply(json.dumps(got))
        except (ValueError, TypeError, KeyError, IndexError, ZeroDivisionError, OverflowError) as error:
            self.reply(json.dumps({'error': str(error)}), status=400)

    def log_message(self, *args):
        pass


PORT = 8317


class Only(ThreadingHTTPServer):
    allow_reuse_address = False
    daemon_threads = True


def window(quiet):
    #The same address each time, so the page open from before only needs a refresh. Another where that one is taken
    try:
        server = Only(('127.0.0.1', PORT), Window)
    except OSError:
        server = Only(('127.0.0.1', 0), Window)
    address = 'http://127.0.0.1:%d/' % server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('The airfoil generator: %s   Ctrl+C ends it, and so does closing the page' % address, flush=True)
    if not quiet:
        webbrowser.open(address)
    try:
        while time.time() - Window.last < 240:
            time.sleep(2)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true', help='the sections with wind tunnel data, made and measured')
    ap.add_argument('--naca', help='print this section, no page')
    ap.add_argument('--re', type=float, default=2e6, help='Reynolds number')
    ap.add_argument('--rows', type=int, default=ROWS, help='rows in the table')
    ap.add_argument('--no-browser', action='store_true', help='serve the page without opening it')
    a = ap.parse_args()
    if a.check:
        check()
    elif a.naca:
        try:
            made = make(a.naca, re_=a.re, count=a.rows)
        except ValueError as error:
            raise SystemExit(str(error))
        print('%s: most lift %.2f at %g deg, %d rows\n' % (made['name'], made['most'][0], made['most'][1], len(made['table'])))
        T.show(made['mach'], made['table'])
    else:
        window(a.no_browser)
