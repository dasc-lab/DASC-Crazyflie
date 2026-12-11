#!/usr/bin/env python3
"""Sense-to-Act in the measured five-box lab, 90 seconds at 20 Hz.

Run from this directory with NumPy, SciPy, PyYAML and Shapely 2.
    python3 sense_to_act.py --offline --seed 7 --log trial.json --plot allocations.png
    python3 sense_to_act.py --sim --vis null --log sim.json --trace sim.npz
    python3 sense_to_act.py --sim --vis vispy --video trial.mp4

The 16 sites are aircraft setpoints in metres. Depots are hover positions.
Launch and landing are outside the mission clock. The order of --ids is
L1 L2 L3 L4 H1 H2 R1 R2. Sensing and repair are simulated even on hardware.
The allocator releases repairs only after a Gaussian decision certificate.
Streaming uses world-frame XYZ velocity in m/s with zero yaw rate.

The simulation checks centre distances, without rotor wash or tracking error.
D1 is only 1.66 cm from the measured boundary. D1, D2 and D3 fail the existing
28 cm hardware launch margin. Resolve the lab geometry and validate vertical
separation before flight. --flight checks the hover_swarm.launch roster and
measured poses before takeoff. A false /swarm/status requests a routed return.
"""
import argparse
import json
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.special import ndtr, ndtri
import shapely as geo
import yaml

if not hasattr(geo, 'linestrings'):
    raise ImportError("sense_to_act.py requires Shapely 2 (pip install 'shapely>=2,<3')")

IDS = (1, 2, 3, 4, 6, 7, 9, 10)
CFG = yaml.safe_load("""
# World coordinates in metres. Preserve the measured order of corners, stations and depots.
duration_s: 90
frequency_hz: 20
seed: 7
max_speed_m_s: 0.55
ceiling_m: 2.10
pair_clearance_m: 0.42
box_padding_m: 0.20
workspace_xy:
  - [2.92572, -2.07372]
  - [2.92216, -0.12901]
  - [2.75112, 1.83534]
  - [0.723128, 2.13332]
  - [-2.37088, 2.15735]
  - [-2.76091, -0.085984]
  - [-2.40635, -1.94006]
  - [0.426214, -2.15337]
  - [2.85931, -2.42335]
# The side faces extend from the measured top vertices to the floor at z = 0.
tops:
  big_green:
    - [1.50356, 0.549503, 1.25447]
    - [1.50274, 1.10609, 1.2578]
    - [0.938544, 1.12724, 1.24535]
    - [0.918948, 0.549247, 1.24188]
  small_green:
    - [0.633736, -0.31059, 0.644162]
    - [0.616144, -0.878139, 0.647109]
    - [0.0460059, -0.856224, 0.636963]
    - [0.0630527, -0.290947, 0.633507]
  small_yellow:
    - [-1.21631, 0.411054, 0.627942]
    - [-1.22407, 0.981856, 0.624767]
    - [-0.648627, 0.981075, 0.629862]
    - [-0.642229, 0.410483, 0.630862]
  big_pink:
    - [-1.09569, -0.551304, 1.22308]
    - [-1.6584, -0.567313, 1.22042]
    - [-1.65043, -1.1325, 1.22158]
    - [-1.07345, -1.1207, 1.22441]
  black:
    - [1.49184, -1.07624, 0.656347]
    - [1.47197, -1.6403, 0.656253]
    - [2.04889, -1.65193, 0.669618]
    - [2.05576, -1.08495, 0.67101]
# Exact aircraft targets for sensing and service. Physical defect positions are unspecified.
setpoints_xyz:
  S01: [1.77203, 0.782178, 1.23237]
  S02: [1.68248, 0.328214, 0.932092]
  S03: [0.707009, 0.348278, 1.24351]
  S04: [0.637169, 1.17015, 0.9701]
  S05: [-0.459258, 1.21093, 0.630555]
  S06: [-1.57527, 0.707213, 0.625494]
  S07: [-1.94411, -0.303612, 1.21957]
  S08: [-0.409735, 0.196215, 0.46957]
  S09: [-0.890934, -0.275263, 0.953592]
  S10: [-0.8906, -1.32651, 1.09862]
  S11: [-1.86706, -1.36202, 1.22146]
  S12: [-0.166689, -1.04921, 0.617832]
  S13: [0.920156, -0.741552, 0.629686]
  S14: [0.823988, -0.0862355, 0.619689]
  S15: [1.23176, -1.63652, 0.635873]
  S16: [1.84011, -0.783461, 0.646618]
depots_xyz:
  D1: [-0.686992, -2.05291, 0.778665]
  D2: [0.191813, -2.03169, 0.719463]
  D3: [0.951712, -2.12134, 0.758511]
  D4: [2.34221, -0.324876, 0.758978]
  D5: [2.40363, 0.37305, 0.786357]
  D6: [2.38962, 1.1882, 0.751659]
  D7: [-2.10139, 1.44523, 0.589171]
  D8: [-2.25087, 0.00793249, 0.66425]
home: {L1: D1, L2: D3, L3: D6, L4: D7, H1: D2, H2: D5, R1: D8, R2: D4}

# Acquisition blocks and service times in seconds. An inconclusive survey goes
# to a high sensor. Damage is hidden from dispatch and used to sample observations.
sensor_information_per_s: {L: 0.45, H: 2.25}
prior: {mean: 1.0, variance: 1.5, damage_threshold: 1.0, delta: 0.10}
jobs:
  S01: {first: L, scan_s: 5,  damage:  2.75, repair_s: 7}
  S02: {first: L, scan_s: 9,  damage: -0.80, repair_s: 6}
  S03: {first: L, scan_s: 13, damage:  2.20, repair_s: 10}
  S04: {first: H, scan_s: 9,  damage:  0.12, repair_s: 8}
  S05: {first: L, scan_s: 14, damage:  2.25, repair_s: 10}
  S06: {first: L, scan_s: 5,  damage: -1.70, repair_s: 6}
  S07: {first: L, scan_s: 10, damage: -0.90, repair_s: 7}
  S08: {first: L, scan_s: 8,  damage:  2.65, repair_s: 6}
  S09: {first: L, scan_s: 6,  damage:  0.25, repair_s: 8}
  S10: {first: L, scan_s: 8,  damage:  2.75, repair_s: 8}
  S11: {first: L, scan_s: 13, damage:  2.40, repair_s: 11}
  S12: {first: H, scan_s: 7,  damage:  1.85, repair_s: 6}
  S13: {first: L, scan_s: 11, damage: -0.65, repair_s: 8}
  S14: {first: L, scan_s: 7,  damage:  1.50, repair_s: 9}
  S15: {first: L, scan_s: 4,  damage: -1.85, repair_s: 5}
  S16: {first: L, scan_s: 6,  damage:  2.55, repair_s: 7}
""")
HZ = CFG['frequency_hz']
STEPS = HZ * CFG['duration_s']
MAX_SPEED = CFG['max_speed_m_s']
PAD = CFG['box_padding_m']
SPACING = CFG['pair_clearance_m']
WORLD = geo.Polygon(CFG['workspace_xy'])
TOPS = {name: np.array(points) for name, points in CFG['tops'].items()}
FOOTPRINTS = {name: geo.Polygon(top[:, :2]) for name, top in TOPS.items()}
# The highest measured corner conservatively bounds each slightly tilted lid.
SOLIDS = [(poly, TOPS[name][:, 2].max()) for name, poly in FOOTPRINTS.items()]
TARGETS = {key: np.array(v) for key, v in CFG['setpoints_xyz'].items()}
DEPOTS = {key: np.array(v) for key, v in CFG['depots_xyz'].items()}
HOME = CFG['home']
ROBOTS = list(HOME)
POINTS = {**DEPOTS, **TARGETS}
JOBS = CFG['jobs']
PRIOR = CFG['prior']
HOMES = np.array([DEPOTS[HOME[r]] for r in ROBOTS])
PADS = HOMES[:, :2]
PAIR_I, PAIR_J = np.triu_indices(len(ROBOTS), 1)
REPAIRERS = [i for i, robot in enumerate(ROBOTS) if robot.startswith('R')]
TRACK_TOL = .05
LAUNCH_MARGIN = .28
TIMES = np.arange(STEPS + 1) / HZ


def norm(vector):
    return np.linalg.norm(vector, axis=-1)


def leg(a, b):
    """Sample a straight segment with a trapezoidal speed profile at 20 Hz."""
    distance = norm(b - a)
    if distance < 1e-9:
        return np.empty((0, 3))
    ramp = min(.55, distance / MAX_SPEED)
    ticks = int(np.ceil((distance / MAX_SPEED + ramp) * HZ))
    duration = ticks / HZ
    t = np.arange(1, ticks + 1) / HZ
    travelled = np.where(t < ramp, t ** 2 / (2 * ramp), t - ramp / 2)
    travelled = np.where(t > duration - ramp, duration - ramp - (duration-t)**2 / (2*ramp), travelled)
    return a + (b-a) * (travelled / (duration-ramp))[:, None]


@lru_cache(None)
def trajectories(source, target):
    return routes(POINTS[source], POINTS[target])


def routes(a, b):
    """Route in the vertical plane of the chord, with a high bypass for traffic."""
    line = geo.LineString([a[:2], b[:2]])
    if line.length < 1e-9:
        return [leg(a, b)]
    if not WORLD.covers(line):
        raise ValueError("Chord leaves the measured workspace")
    direction = (b-a)[:2] / line.length
    # Each intersection supplies entry/exit coordinates above the padded top.
    # Keep the actual measured quadrilateral orientations, including the black box.
    barriers = []
    for footprint, z in SOLIDS:
        crossing = line.intersection(footprint.buffer(PAD + .012, quad_segs=32))
        if crossing.is_empty:
            continue
        left, right = sorted(line.project(geo.Point(q)) for q in (crossing.coords[0], crossing.coords[-1]))
        barriers.append((left, right, z + PAD + .02))
    nodes = [(0., a[2])]
    for left, right, height in sorted(barriers):
        nodes.extend([(left, height), (right, height)])
    nodes.append((line.length, b[2]))
    nodes.sort()

    def visible(left, right):
        x, z = left
        y, w = right
        if y <= x:
            return False
        for start, stop, height in barriers:
            if y <= start or x >= stop:
                continue
            for t in (max(x, start), min(y, stop)):
                if z + (w-z) * (t-x) / (y-x) < height - 1e-9:
                    return False
        return True

    # Shortest path among the visible upper corners of the barrier intervals.
    cost = [0.]
    paths = [[a]]
    for j, node in enumerate(nodes[1:], 1):
        choices = [(cost[i] + np.hypot(node[0]-prev[0], node[1]-prev[1]), i)
                   for i, prev in enumerate(nodes[:j]) if visible(prev, node)]
        if choices:
            distance, prev = min(choices)
            paths.append(paths[prev] + [np.r_[a[:2] + direction * node[0], node[1]]])
            cost.append(distance)
        else:
            paths.append([])
            cost.append(np.inf)
    cruise = min(CFG['ceiling_m'] - .22, 1.78)
    bypass = [a, np.r_[a[:2], cruise], np.r_[b[:2], cruise], b]
    candidates = []
    for route in (paths[-1], bypass):
        if route:
            route[-1] = b
            candidates.append(np.vstack([leg(p, q) for p, q in zip(route, route[1:])]))
    return candidates


def closest_between(relative, dimensions=3):
    """Project the relative motion onto each linear 50 ms integration interval."""
    start = relative[:-1, ..., :dimensions]
    change = np.diff(relative[..., :dimensions], axis=0)
    times = -np.sum(start * change, axis=-1) / np.maximum(1e-20, np.sum(change**2, axis=-1))
    fraction = np.clip(times, 0., 1.)
    return norm(start + change * fraction[..., None]), fraction


def separation(t, xyz, dimensions):
    """Closest approach among all 28 pairs, with the within-tick minima for plotting."""
    relative = xyz[:, PAIR_I] - xyz[:, PAIR_J]
    closest, fraction = closest_between(relative, dimensions)
    i, k = np.unravel_index(closest.argmin(), closest.shape)
    offset = fraction[i, k]
    vector = relative[i, k] + offset * (relative[i + 1, k] - relative[i, k])
    event = dict(pair=[str(ROBOTS[PAIR_I[k]]), str(ROBOTS[PAIR_J[k]])],
                 time_s=float(t[i] + offset * (t[i+1] - t[i])),
                 xyz_m=float(np.linalg.norm(vector)), xy_m=float(np.linalg.norm(vector[:2])),
                 vertical_m=float(abs(vector[2])))
    # Display the nearest pair at each frame and insert the exact within-frame minima.
    pairs = closest.argmin(axis=1)
    f = fraction[np.arange(len(pairs)), pairs]
    frame_distance = np.linalg.norm(relative[:, :, :dimensions], axis=2).min(axis=1)
    times = np.column_stack((t[:-1], t[:-1] + np.diff(t) * f)).ravel()
    curve = np.column_stack((frame_distance[:-1], closest.min(axis=1))).ravel()
    return np.r_[times, t[-1]], np.r_[curve, frame_distance[-1]], event


def clearances(p):
    """Check every chord against the concave boundary and the extruded boxes."""
    a, b = p[:-1, :, :2], p[1:, :, :2]
    moving = np.any(a != b, axis=-1)
    legs = geo.points(a)
    if moving.any():
        legs[moving] = geo.linestrings(np.stack([a[moving], b[moving]], axis=1))
    if not geo.covers(WORLD, legs).all():
        raise RuntimeError("Centre path leaves the measured workspace")
    # The lower endpoint altitude and the planar distance give a conservative
    # lower bound, even when their minima occur at different times.
    low = np.minimum(p[:-1, :, 2], p[1:, :, 2])
    box = min(float(np.hypot(geo.distance(legs, poly), np.maximum(0., low-z)).min())
              for poly, z in SOLIDS)
    edge = float(geo.distance(legs, WORLD.boundary).min())
    return box, edge


def check_motion(a, b, flight=False):
    p = np.stack([a, b])
    if not np.isfinite(p).all() or p[..., 2].min() <= 0 or p[..., 2].max() > CFG['ceiling_m']:
        raise RuntimeError("Invalid position or altitude outside the lab")
    distance, _ = closest_between(p[:, PAIR_I] - p[:, PAIR_J])
    if distance.min() < SPACING:
        raise RuntimeError("Drone separation below the 3D limit")
    box, wall = clearances(p)
    if box < PAD or (flight and wall < .26):
        raise RuntimeError("Inadequate clearance along the commanded or measured segment")


def check_pads(p, flight=False):
    if p.shape != (8, 3) or not np.isfinite(p).all() or np.any(abs(p[:, 2]) > .12):
        raise ValueError("Expected eight floor positions within 0.12 m of z=0")
    xy = p[:, :2]
    if norm(xy - PADS).max() > TRACK_TOL:
        raise ValueError("Each launch pad must lie under its assigned depot, in --ids order")
    if norm(xy[PAIR_I] - xy[PAIR_J]).min() < SPACING + .06:
        raise ValueError("Launch columns need 0.48 m between centres")
    points = geo.points(xy)
    if not geo.covers(WORLD, points).all() or any(geo.distance(points, poly).min() < LAUNCH_MARGIN
                                                 for poly, _ in SOLIDS):
        raise ValueError("Launch columns must be inside the lab and clear of the boxes")
    if flight:
        gaps = geo.distance(points, WORLD.boundary)
        bad = sorted(HOME[r] for r, gap in zip(ROBOTS, gaps) if gap < LAUNCH_MARGIN)
        if bad:
            raise ValueError("Hardware launch requires 0.28 m from the boundary at " + ", ".join(bad))


class Mission:
    """Reserve collision-checked routes online and dispatch jobs as observations arrive."""

    def __init__(self, seed):
        self.seed = seed
        self.rng = {s: np.random.default_rng([seed, int(s[1:])]) for s in JOBS}
        self.info = {s: 1. / PRIOR['variance'] for s in JOBS}
        self.mean = {s: PRIOR['mean'] for s in JOBS}
        self.waiting = {s: j['first'] for s, j in JOBS.items()}
        self.decisions = {}
        self.repairs = {}
        self.events = []
        # Future reservations are separate from measured positions.
        self.position = np.repeat(HOMES[None], STEPS + 1, axis=0)
        self.xyz = np.empty_like(self.position)
        self.last = -1
        self.phase = np.full((STEPS + 1, 8), 'rest', dtype='<U10')
        self.task = np.full((STEPS + 1, 8), '', dtype='<U3')
        self.dest = list(HOME.values())
        self.available = np.zeros(8, dtype=int)
        self.arrival = np.zeros(8, dtype=int)
        self.work_end = np.zeros(8, dtype=int)

    def observe(self, s, robot, t, seconds):
        # The hidden damage index enters only the observation generator.
        weight = CFG['sensor_information_per_s'][robot[0]] * seconds
        sample = self.rng[s].normal(JOBS[s]['damage'], 1. / np.sqrt(weight))
        self.info[s] += weight
        self.mean[s] += weight * (sample - self.mean[s]) / self.info[s]
        variance = 1. / self.info[s]
        nearest = min(norm(self.xyz[t, i] - TARGETS[s]) for i in REPAIRERS)
        probability = (JOBS[s]['repair_s'] + .01 * nearest + 10.) / 210.
        threshold = PRIOR['damage_threshold']
        boundary = threshold + np.sqrt(variance) * ndtri(probability)
        repair = self.mean[s] >= boundary
        # Reversal and task error are nested tails of the same posterior.
        # Certify against the more restrictive of their two boundaries.
        margin = (self.mean[s] - max(boundary, threshold) if repair
                  else min(boundary, threshold) - self.mean[s])
        sigma = np.sqrt(variance)
        certified = margin >= ndtri(1. - PRIOR['delta']) * sigma
        action = ('repair' if repair else 'clear') if certified else 'review'
        self.events.append(dict(time_s=t/HZ, robot=robot, site=s, event=action, seconds=seconds,
                                mean=round(self.mean[s], 5), variance=round(variance, 5),
                                risk=round(ndtr(-margin / sigma), 6)))
        if certified:
            self.decisions[s] = (t/HZ, action)
            if repair:
                self.waiting[s] = 'R'
        else:
            self.waiting[s] = 'H'

    def reserve(self, i, target, t, latest=STEPS, candidates=None):
        """Delay departure or pass above traffic. Parked aircraft keep their positions."""
        other = [k for k in range(8) if k != i]
        until = max(self.arrival)
        best = None
        if candidates is None:
            candidates = trajectories(self.dest[i], target)
        for route in candidates:
            for delay in range(0, 5 * HZ + 1, HZ // 5):
                start, end = t + delay, t + delay + len(route)
                if end > latest or (best is not None and end >= best[0]):
                    break
                # Previously reserved motion already respects our current hover.
                limit = max(end, until)
                proposed = np.vstack((self.position[t, i], route,
                                      np.repeat(route[-1:], limit - end, axis=0)))
                delta = proposed[:, None] - self.position[start:limit+1, other]
                if closest_between(delta)[0].min() >= SPACING + .012:
                    best = end, start, route
                    break
        if best is None:
            return False
        end, start, route = best
        self.position[start+1:end+1, i] = route
        self.position[end+1:, i] = POINTS[target]
        self.phase[t:start, i] = 'yield'
        self.phase[start:end, i] = 'return' if target in DEPOTS else 'transit'
        self.task[t:end, i] = target
        self.arrival[i] = self.available[i] = end
        self.dest[i] = target
        return True

    def return_plan(self):
        """Try direct, deconflicted routes home before retracing executed motion."""
        past = self.position[:max(0, self.last)+1]
        start = past[-1]
        plan = Mission(self.seed)
        plan.position[:] = start
        for i, home in enumerate(HOMES):
            if norm(start[i] - home) < 1e-8:
                continue
            chord = geo.LineString([start[i, :2], home[:2]])
            if chord.length > 1e-9 and not WORLD.covers(chord):
                return past[::-1]
            if not plan.reserve(i, HOME[ROBOTS[i]], 0, candidates=routes(start[i], home)):
                return past[::-1]
        return plan.position[:max(plan.arrival)+1]

    def complete(self, i, t):
        robot, site = ROBOTS[i], self.dest[i]
        seconds = (t - self.arrival[i]) / HZ
        if robot.startswith('R'):
            self.repairs[site] = (t/HZ, robot)
            self.events.append(dict(time_s=t/HZ, robot=robot, site=site, event='repaired', seconds=seconds))
        else:
            self.observe(site, robot, t, seconds)

    def dispatch(self, role, t):
        free = [i for i, robot in enumerate(ROBOTS) if robot[0] == role and self.available[i] <= t]
        sites = [s for s, needed in self.waiting.items() if needed == role]
        if free and sites:
            def dwell(s):
                if role == 'R':
                    return JOBS[s]['repair_s']
                return 6 if self.info[s] > 1. / PRIOR['variance'] else JOBS[s]['scan_s']

            def travel(i, s):
                return 0 if self.dest[i] == s else len(trajectories(self.dest[i], s)[0])

            def deadline(i, s):
                home = HOME[ROBOTS[i]]
                return STEPS - dwell(s) * HZ - min(map(len, trajectories(s, home)))

            # Keep the usual minimum-travel assignment, but prioritize a repair
            # if only one aircraft can still service it and get home in time.
            costs = np.array([[travel(i, s) for s in sites] for i in free])
            for col, s in enumerate(sites):
                if role == 'R':
                    eligible = [i for i in REPAIRERS
                                if max(t, self.available[i]) + travel(i, s) <= deadline(i, s)]
                    if len(eligible) == 1 and eligible[0] in free:
                        costs[free.index(eligible[0]), col] -= STEPS
                for row, i in enumerate(free):
                    if t + travel(i, s) > deadline(i, s):
                        costs[row, col] = 2 * STEPS
            rows, cols = linear_sum_assignment(costs)
            for row, col in zip(rows, cols):
                i, s = free[row], sites[col]
                # Leave time for the dwell and the shortest return. A late
                # job stays pending and the report marks the run incomplete.
                latest = deadline(i, s)
                if t > latest or (self.dest[i] != s and not self.reserve(i, s, t, latest)):
                    continue
                self.available[i] = max(t, self.available[i])
                self.arrival[i] = self.available[i]
                self.waiting.pop(s)
                self.available[i] += dwell(s) * HZ
                self.work_end[i] = self.available[i]
                work = slice(self.arrival[i], self.available[i])
                self.phase[work, i] = 'repair' if role == 'R' else 'sense'
                self.task[work, i] = s
        for i in free:
            home = HOME[ROBOTS[i]]
            if self.available[i] <= t and self.dest[i] != home:
                if not self.reserve(i, home, t):
                    self.phase[t, i] = 'yield'

    def tick(self, t, measured):
        # Validate the entire preceding dwell before its observation or repair
        # can be credited. An out-of-tolerance tick aborts the mission.
        if norm(measured - self.position[t]).max() > TRACK_TOL:
            raise RuntimeError("Tracking error exceeds 5 cm")
        self.xyz[t] = measured
        self.last = t
        if t:
            for i in np.flatnonzero(self.work_end == t):
                self.complete(i, t)
        if t < STEPS:
            for role in ('L', 'H', 'R'):
                self.dispatch(role, t)

    def summary(self, ids):
        """Report only executed intervals. Never count outstanding reservations."""
        n = max(0, self.last)
        p = self.xyz[:self.last+1]
        workload, drones = {}, {}
        for i, (r, cf_id) in enumerate(zip(ROBOTS, ids)):
            active = np.isin(self.phase[:n, i], ['sense', 'repair'])
            sites, counts = np.unique(self.task[:n, i][active], return_counts=True)
            by_site = dict(zip(sites, counts / HZ))
            away = np.flatnonzero(self.phase[:n, i] != 'rest')
            home_s = float((away[-1]+1)/HZ) if away.size else 0.
            if not len(p) or norm(p[-1, i] - HOMES[i]) > TRACK_TOL:
                home_s = None
            workload[r] = dict(depot=HOME[r], seconds=float(active.sum()/HZ), by_site=by_site,
                               home_s=home_s)
            drones[cf_id] = dict(robot=r, role={'L': 'scout', 'H': 'high', 'R': 'repair'}[r[0]],
                                 dwell_s=by_site)
        duty = {role: sum(w['seconds'] for r, w in workload.items() if r[0] == role)
                for role in ('L', 'H', 'R')}
        pois = {}
        for site in JOBS:
            service = sum(workload[r]['by_site'].get(site, 0.) for r in ROBOTS if r[0] == 'R')
            pois[site] = dict(decision=self.decisions.get(site, (None, 'sense'))[1],
                              mean=self.mean[site], variance=1. / self.info[site], service_s=service,
                              certified=site in self.decisions, repaired=site in self.repairs)
        returns = [w['home_s'] for w in workload.values()]
        data = dict(seed=self.seed, duration_s=n/HZ, passed=False, drones=drones, pois=pois,
                    sensing_low_s=duty['L'], sensing_high_s=duty['H'], repair_s=duty['R'],
                    concurrent_service_s=float(np.all(self.phase[:n, 6:] == 'repair', axis=1).sum()/HZ),
                    classified=len(self.decisions), completed_repairs=len(self.repairs),
                    repaired=len(self.repairs), last_return_s=None if None in returns else max(returns),
                    workload=workload, events=self.events)
        if not n:
            return data
        times = TIMES[:n+1]
        near = separation(times, p, 3)[2]
        horizontal = separation(times, p, 2)[2]
        box, edge = clearances(p)
        speed = float(norm(np.diff(p, axis=0) * HZ).max())
        expected = {s for s, row in JOBS.items() if row['damage'] >= PRIOR['damage_threshold']}
        certified = {s for s, (_, action) in self.decisions.items() if action == 'repair'}
        valid = (n == STEPS and len(self.decisions) == len(JOBS) and expected == certified == set(self.repairs)
                 and all(abs(pois[s]['service_s'] - JOBS[s]['repair_s']) < 1e-8 for s in self.repairs)
                 and norm(p[-1] - HOMES).max() <= TRACK_TOL and np.all(self.available <= n)
                 and near['xyz_m'] >= SPACING and box >= PAD and speed <= MAX_SPEED + 1e-5
                 and p[..., 2].min() > 0 and p[..., 2].max() <= CFG['ceiling_m'])
        data.update(passed=bool(valid), closest_3d=near, closest_horizontal=horizontal,
                    min_pair_m=near['xyz_m'], minimum_pair_m=near['xyz_m'],
                    min_box_clearance_lower_bound_m=box, min_boundary_m=edge,
                    minimum_clearance_m=min(box, edge), max_speed_m_s=speed)
        return data


def draw_lab(visualizer):
    """Use the measured vertices directly, including the tilted top faces."""
    colors = ['#31865e', '#6bab69', '#e7bd3c', '#d6809d', '#353c46']
    boundary = np.array(WORLD.exterior.coords)
    outline = np.column_stack([boundary, np.full(len(boundary), .01)])
    markers = np.array(list(TARGETS.values()))
    faces = [[0, 1, 2, 3], [4, 5, 6, 7]]
    for i in range(4):
        j = (i+1) % 4
        faces.append([i, j, j+4, i+4])
    boxes = []
    for top, color in zip(TOPS.values(), colors):
        bottom = top.copy()
        bottom[:, 2] = 0.
        boxes.append((np.vstack([bottom, top]), color))
    if hasattr(visualizer, 'ax'):
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection

        ax = visualizer.ax
        for vertices, color in boxes:
            ax.add_collection3d(Poly3DCollection(vertices[faces], facecolors=color,
                                                 edgecolors=color, alpha=.45, linewidths=.6))
        ax.plot(*outline.T, color='slategrey')
        ax.scatter(*markers.T, color='black', marker='x')
        ax.scatter(*HOMES.T, color='steelblue', marker='o', facecolors='none')
        ax.set(xlim=(-3, 3.1), ylim=(-2.6, 2.3), zlim=(0, CFG['ceiling_m']))
        if hasattr(ax, 'set_box_aspect'):
            ax.set_box_aspect((6.1, 4.9, CFG['ceiling_m']))
    elif hasattr(visualizer, 'view'):
        from vispy import scene

        parent = visualizer.view.scene
        triangles = np.array([[a, b, c] for a, b, c, d in faces] +
                             [[a, c, d] for a, b, c, d in faces], dtype=np.uint32)
        for vertices, color in boxes:
            scene.visuals.Mesh(vertices=vertices, faces=triangles, color=color, parent=parent)
        scene.visuals.Line(pos=outline, color='white', parent=parent)
        scene.visuals.Markers(parent=parent).set_data(markers, face_color='white', size=8)
        scene.visuals.Markers(parent=parent).set_data(HOMES, face_color='skyblue', size=9)
        visualizer.view.camera.set_state(azimuth=16, elevation=53, center=(0., 0., .6),
                                         scale_factor=7.1)


class OperatorStop(RuntimeError):
    """The operator requested a controlled return to the pads."""


class SwarmShutdown(RuntimeError):
    """The ROS shutdown handler owns the vehicles."""


class CrazyflieFleet:
    def __init__(self, ids, sim, options):
        from pycrazyswarm import Crazyswarm

        class ExperimentSwarm(Crazyswarm):
            airborne = False
            shutting_down = False

            def status_update(self, msg):
                # A single thread owns all mission and return setpoints. The
                # stock formation return is planar and has no model of our boxes.
                if not msg.data:
                    self.triggered = True

            def emergency_land(self):
                self.shutting_down = True
                if self.airborne:
                    for cf in self.allcfs.crazyflies:
                        cf.notifySetpointsStop(remainValidMillisecs=0)
                    super().emergency_land()

        self.sim = sim
        self.recovering = False
        if sim:
            config = [dict(id=i, channel=1, initialPosition=[float(x), float(y), 0.])
                      for i, (x, y) in zip(ids, PADS)]
        else:
            import rospy
            # hover_swarm.launch loads the actual radio roster here. Check it
            # before constructing Crazyswarm, which installs fleet-wide callbacks.
            config = rospy.get_param('/crazyflies')
            roster = [int(row['id']) for row in config]
            if sorted(roster) != sorted(ids):
                raise ValueError("The launched /crazyflies IDs must match the eight selected IDs")
            configured = {int(row['id']): row['initialPosition'] for row in config}
            check_pads(np.array([configured[i] for i in ids], dtype=float), flight=True)
        config = yaml.safe_dump(dict(crazyflies=config), default_flow_style=False)
        self.swarm = ExperimentSwarm(crazyflies_yaml=config, args=options)
        self.clock = self.swarm.timeHelper
        self.cfs = [self.swarm.allcfs.crazyfliesById[i] for i in ids]
        if not sim:
            configured = np.array([cf.initialPosition for cf in self.cfs])
            if np.max(norm(self.positions() - configured)) > .12:
                raise ValueError("Measured launch positions must match the configured IDs and pads")
        else:
            draw_lab(self.clock.visualizer)

    def check_operator(self):
        if self.clock.isShutdown() or self.swarm.shutting_down:
            raise SwarmShutdown("Control handed to the ROS shutdown handler")
        if self.swarm.triggered and not self.recovering:
            raise OperatorStop("Operator requested a return to the pads")

    def time(self):
        return self.clock.time()

    def positions(self):
        self.check_operator()
        if self.sim:
            p = np.array([cf.position() for cf in self.cfs])
        else:
            p = []
            for cf in self.cfs:
                frame = '/cf{}'.format(cf.id)
                stamp = cf.tf.getLatestCommonTime('/world', frame)
                if not 0. <= self.time() - stamp.to_sec() <= .20:
                    raise RuntimeError("Missing fresh world pose for " + frame)
                p.append(cf.tf.lookupTransform('/world', frame, stamp)[0])
            p = np.array(p)
        if p.shape != (8, 3) or not np.isfinite(p).all():
            raise RuntimeError("Invalid fleet positions")
        return p

    def takeoff(self):
        colors = {'L': (.86, .15, .19), 'H': (1., .77, .12), 'R': (.09, .67, .39)}
        for cf, robot in zip(self.cfs, ROBOTS):
            self.check_operator()
            cf.setLEDColor(*colors[robot[0]])
        self.check_operator()
        self.swarm.airborne = True
        for cf, home in zip(self.cfs, HOMES):
            cf.takeoff(targetHeight=float(home[2]), duration=2.5)
        self.clock.sleep(3.0)

    def command(self, u):
        for cf, xyz in zip(self.cfs, u):
            self.check_operator()
            cf.cmdVelocityWorld(xyz, yawRate=0.)

    def step(self):
        self.clock.sleepForRate(HZ)

    def land(self):
        # Explicit handoff from streaming to onboard high-level commands.
        self.command(np.zeros((8, 3)))
        for cf in self.cfs:
            self.check_operator()
            cf.notifySetpointsStop(remainValidMillisecs=100)
        self.clock.sleep(.15)
        for cf in self.cfs:
            self.check_operator()
            cf.land(targetHeight=.04, duration=3.)
        # The simulated firmware enters IDLE at the trajectory endpoint. Its
        # position is undefined if the simulator advances HIGH_POLY past it.
        self.clock.sleep(3. if self.sim else 3.5)
        if self.sim:
            for cf in self.cfs:
                cf.stop()
        self.swarm.airborne = False

    def track(self, p, start, end):
        # Single integrator with feedforward velocity and feedback on the
        # measured position error. Check the entire predicted step before use.
        u = HZ * (end - start) + 3. * (start - p)
        u *= np.minimum(1., MAX_SPEED / np.maximum(norm(u), 1e-9))[:, None]
        check_motion(p, p + u / HZ, flight=not self.sim)
        self.command(u)
        self.step()

    def recover(self, mission):
        """Return together using the same geometry and separation checks."""
        if not self.swarm.airborne:
            return
        self.recovering = True
        print("Returning to the launch pads.", flush=True)
        self.command(np.zeros_like(HOMES))
        path = mission.return_plan()
        index = 0
        while True:
            try:
                p = self.positions()
                if norm(p - HOMES).max() <= TRACK_TOL:
                    self.land()
                    return
                # Skip stationary intervals. Keep the common time index so no
                # aircraft cuts across another's reserved path.
                while index+1 < len(path) and np.array_equal(path[index], path[index+1]):
                    index += 1
                start = path[index]
                if norm(p - start).max() > TRACK_TOL or index+1 == len(path):
                    self.track(p, start, start)
                else:
                    self.track(p, start, path[index+1])
                    index += 1
            except SwarmShutdown:
                raise
            except Exception as exc:
                if self.sim:
                    raise
                print("Holding for fresh poses and a clear return path: {}".format(exc), flush=True)
                for _ in range(HZ):
                    self.command(np.zeros_like(HOMES))
                    self.step()


INK, MUTED, GRID = '#172D3C', '#516677', '#D5DEE4'
PLOT_ROLES = {
    'L': ('Low', '#CF3E46', '#FCE6E5', '#B32D39', 'white'),
    'H': ('High', '#EAC33A', '#FFF6CE', '#926700', '#342C09'),
    'R': ('Repair', '#21835A', '#E0F4E9', '#126941', 'white'),
}


def draw_allocations(ax, t, robots, phases, targets, workload):
    ax.set_ylim(len(robots) - .5, -.5)
    ax.set_yticks(range(len(robots)))
    ax.set_yticklabels([PLOT_ROLES[r[0]][0] + ' ' + r[1:].zfill(2) for r in robots],
                       fontsize=11.5, weight='semibold')
    for row, robot in enumerate(robots):
        _, solid, light, dark, text = PLOT_ROLES[robot[0]]
        ax.get_yticklabels()[row].set_color(dark)
        if row % 2 == 0:
            ax.axhspan(row-.5, row+.5, lw=0, color='#F3F6F8', zorder=-2)
        phases_i, targets_i = phases[:, row], targets[:, row]
        changed = (phases_i[1:] != phases_i[:-1]) | (targets_i[1:] != targets_i[:-1])
        edges = np.unique(np.r_[0, np.flatnonzero(changed)+1, len(t)-1])
        totals = {}
        for left, right in zip(edges, edges[1:]):
            phase, target = phases_i[left], targets_i[left]
            x, duration = t[left], t[right] - t[left]
            if phase == 'rest':
                continue
            if phase == 'return':
                ax.plot([x, x+duration], [row, row], color='#8595A2', lw=2.5,
                        dashes=(4, 2), dash_capstyle='butt')
            elif phase == 'yield':
                ax.barh(row, duration, .64, left=x, color='#91A2AF', linewidth=0)
            elif phase == 'transit':
                ax.barh(row, duration, .64, left=x, color=light, edgecolor=solid,
                        hatch='/////', linewidth=.55)
            elif phase in ('repair', 'sense'):
                totals[target] = totals.get(target, 0.) + duration
                ax.barh(row, duration, .64, left=x, color=solid, edgecolor='white', linewidth=.8)
                ax.text(x+duration/2, row, target, ha='center', va='center', fontsize=9.7,
                        color=text, weight='bold')
            else:
                raise ValueError('Unrecognized activity ' + phase)
        expected = workload[robot]['by_site']
        assert totals.keys() == expected.keys() and all(np.isclose(v, expected[k]) for k,v in totals.items())
        ax.text(1.017, row, f'{sum(totals.values()):g} s', transform=ax.get_yaxis_transform(),
                va='center', fontsize=10.5, weight='semibold', color=dark)
    ax.text(1.017, 1.023, 'On site', transform=ax.transAxes, color=MUTED, fontsize=10, weight='semibold')
    for edge in [3.5, 5.5]:
        ax.axhline(edge, color=GRID, lw=1)
    ax.set_xlabel('Mission time (s)', labelpad=6, color=MUTED)


def plot_allocations(path, mission, summary):
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from matplotlib.transforms import Bbox

    t, xyz = TIMES, mission.xyz
    times, distances, near = separation(t, xyz, 3)
    htimes, horizontal, crossing = separation(t, xyz, 2)
    plt.rcParams.update({'font.family':'DejaVu Sans', 'hatch.linewidth':.72, 'svg.fonttype':'none'})
    fig = plt.figure(figsize=(14.8, 8.65), facecolor='white')
    start, width = .098, .831
    ax = fig.add_axes([start,.414,width,.45])
    sep = fig.add_axes([start,.092,width,.193])
    for axes in (ax, sep):
        axes.set_xlim(t[0], t[-1])
        axes.set_xticks(np.arange(0,t[-1]+.01,10))
        axes.spines[:].set_visible(False)
        axes.spines['bottom'].set_visible(True)
        axes.spines['bottom'].set_color('#9EAFBB')
        axes.tick_params(length=0, pad=7, labelsize=10.5, labelcolor=MUTED)
        axes.set_axisbelow(True)
        axes.grid(axis='x', color=GRID, lw=.85)
    draw_allocations(ax, t, ROBOTS, mission.phase, mission.task, summary['workload'])
    fig.text(.03,.946,'Drone allocations',fontsize=21,weight='bold',color=INK)
    fig.text(.03,.907,f"Five-box lab   /   Seed {summary['seed']}   /   {len(TARGETS)} flight setpoints",
             fontsize=11.3,color=MUTED)
    handles = [Patch(facecolor='#50687C',label='Sensing or repair'),
               Patch(facecolor='#F2F5F7',edgecolor=MUTED,linewidth=.5,hatch='/////',label='Travel to setpoint'),
               Line2D([],[],color='#8595A2',lw=2.5,ls=(0,(4,2)),label='Return to depot'),
               Patch(facecolor='#91A2AF',label='Waiting'),
               Patch(facecolor='white',edgecolor=GRID,label='At depot')]
    fig.legend(handles=handles, ncol=5, loc='center right', bbox_to_anchor=(.98,.946),
               handlelength=2, handleheight=1.1, columnspacing=1.4, handletextpad=.65,
               fontsize=10.2, labelcolor=INK, frameon=False)

    sep.set_ylim(0, max(1.1, distances.max()+.045))
    sep.set_yticks([0,.2,.4,.6,.8,1.])
    sep.grid(axis='y',color='#E2E9ED',linewidth=.65)
    sep.set_ylabel('Distance (m)', color=MUTED, fontsize=11, labelpad=11)
    sep.set_xlabel('Mission time (s)', color=MUTED, labelpad=6)
    sep.plot(htimes, horizontal, color='#9576B4', lw=1.55, label='Horizontal')
    sep.plot(times, distances, color='#124E68', lw=2.1, label='3D center distance')
    sep.axhline(SPACING, color='#C13938', lw=1.4,ls=(0,(5,3)),label=f'3D limit  {SPACING:.2f} m')
    for event, key, color in [(near,'xyz_m','#124E68'), (crossing,'xy_m','#8358A7')]:
        x, y = event['time_s'], event[key]
        sep.scatter(x, y, s=60, facecolor=color,edgecolor='white',linewidth=1.4,zorder=5)
        caption = ' / '.join(event['pair']) + f'   {100*y:.2f} cm'
        shift = (-10, -39) if key=='xyz_m' else (21, 9)
        sep.annotate(caption, (x,y), xytext=shift, textcoords='offset points', ha='center' if key=='xyz_m' else 'left',
                     fontsize=10, color=color, weight='bold', bbox=dict(boxstyle='round,pad=.22',fc='white',ec='none',alpha=.94),
                     arrowprops=dict(arrowstyle='-',color=color,lw=.8,shrinkB=4))
    fig.text(.03,.315,'Closest pair over time',fontsize=15,weight='bold',color=INK)
    lines, names = sep.get_legend_handles_labels()
    fig.legend([lines[j] for j in (1,0,2)], [names[j] for j in (1,0,2)], ncol=3, frameon=False,
               bbox_to_anchor=(.95,.326),loc='center right',fontsize=10.4,labelcolor=INK,handlelength=2.6)
    fig.text(.03,.013, f"Source   /   {HZ} Hz mission trace, including closest approaches between samples. "
             f"Each curve tracks the smallest distance across all {len(ROBOTS)*(len(ROBOTS)-1)//2} pairs.", fontsize=9.7,color=MUTED)
    fig.savefig(path,dpi=180)
    # Keep a standalone vector timeline for slides and papers.
    fig.savefig(path.with_suffix('.svg'),bbox_inches=Bbox.from_extents(0, .346*8.65, 14.8, 8.65))
    plt.close(fig)


def execute(mission, fleet):
    """Advance the scheduler once per feedback sample, in all three modes."""
    if fleet is None:
        for t in range(STEPS + 1):
            mission.tick(t, mission.position[t])
        return
    pads = fleet.positions()
    check_pads(pads, flight=not fleet.sim)
    fleet.takeoff()
    start = fleet.time()
    for t in range(STEPS + 1):
        p = fleet.positions()
        if abs(fleet.time() - start - t / HZ) > .10:
            raise RuntimeError("Mission clock drift exceeded 100 ms")
        previous = mission.xyz[t-1] if t else HOMES
        check_motion(previous, p, flight=not fleet.sim)
        mission.tick(t, p)
        if t < STEPS:
            fleet.track(p, mission.position[t], mission.position[t+1])
    if norm(p - HOMES).max() > TRACK_TOL:
        raise RuntimeError("Mission ended away from the assigned depots")
    fleet.land()
    landed = fleet.positions()
    if np.any(landed[:, 2] > .12) or norm(landed[:, :2] - pads[:, :2]).max() > .12:
        raise RuntimeError("Landing was not confirmed at all eight pads")


def run(fleet, seed, ids, log=None, plot=None, trace=None):
    mission = Mission(seed)
    started = fleet.time() if fleet else 0.
    result = 'interrupted'
    try:
        execute(mission, fleet)
        result = 'completed'
    except SwarmShutdown:
        result = 'swarm_shutdown'
        raise
    except (Exception, KeyboardInterrupt) as exc:
        if isinstance(exc, OperatorStop):
            result = 'operator_stop'
        if fleet:
            fleet.recover(mission)
        if not isinstance(exc, OperatorStop):
            raise
    finally:
        summary = mission.summary(ids)
        if result == 'completed' and not summary['passed']:
            result = 'incomplete'
        summary['result'] = result
        summary['passed'] = result == 'completed'
        summary['elapsed_s'] = round(fleet.time() - started, 2) if fleet else summary['duration_s']
        if log:
            log.write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
        if trace:
            done = slice(0, mission.last+1)
            np.savez_compressed(trace, t=TIMES[done], xyz=mission.xyz[done], robots=ROBOTS,
                                phase=mission.phase[done], target=mission.task[done], ids=ids)
        print('{} | {:.2f} s | {} decisions | {} repairs'.format(
            result, summary['duration_s'], len(mission.decisions), len(mission.repairs)))
        if 'closest_3d' in summary:
            for name, key in [('closest_3d', 'xyz_m'), ('closest_horizontal', 'xy_m')]:
                event = summary[name]
                print('{}  {}  {:.4f} m at {:.3f} s (vertical {:.4f} m)'.format(
                    name, '/'.join(event['pair']), event[key], event['time_s'], event['vertical_m']))
    if plot and mission.last == STEPS:
        plot_allocations(plot, mission, summary)
    return result == 'completed'


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--offline', action='store_true',
                      help='run the ideal single-integrator model')
    mode.add_argument('--sim', action='store_true', help='run the Crazyswarm simulator')
    mode.add_argument('--flight', action='store_true', help='connect to the launched lab fleet')
    parser.add_argument('--ids', type=int, nargs=8, default=IDS, metavar='ID')
    parser.add_argument('--seed', type=int, default=CFG['seed'])
    parser.add_argument('--log', type=Path,
                        help='write decisions, service and per-ID workload as JSON')
    parser.add_argument('--plot', type=Path, help='write chart.png and the allocation timeline as chart.svg')
    parser.add_argument('--trace', type=Path, help='write measured positions, phases and setpoints as NPZ')
    # These options are forwarded to the repository simulator.
    parser.add_argument('--vis', choices=('mpl', 'vispy', 'null'), default='mpl')
    parser.add_argument('--video', help='Crazyswarm simulator video path (vispy backend)')
    args = parser.parse_args()
    if len(set(args.ids)) != 8 or any(i < 0 or i > 255 for i in args.ids):
        parser.error('--ids requires eight distinct radio IDs in [0, 255]')
    if args.seed < 0:
        parser.error('seed must be nonnegative')
    if args.video and not (args.sim and args.vis == 'vispy'):
        parser.error('--video requires --sim --vis vispy')
    if args.plot and args.plot.suffix.lower() != '.png':
        parser.error('--plot requires a .png file')
    if args.trace and args.trace.suffix != '.npz':
        parser.error('--trace requires a .npz file')
    outputs = [path for path in (args.log, args.plot, args.trace) if path]
    if args.plot:
        outputs.append(args.plot.with_suffix('.svg'))
    if args.video:
        outputs.append(Path(args.video))
    if any(not path.parent.is_dir() or path.is_dir() for path in outputs):
        parser.error('output paths must be files in existing directories')
    if len({path.resolve() for path in outputs}) != len(outputs):
        parser.error('output paths must be distinct')
    if args.flight:
        # Reject an unsuitable surveyed layout before connecting to the radio.
        try:
            check_pads(np.column_stack([PADS, np.zeros(8)]), flight=True)
        except ValueError as exc:
            parser.error(str(exc))
    fleet = None
    if not args.offline:
        options = ['--sim', '--vis', args.vis, '--dt', str(1. / HZ)] if args.sim else []
        if args.video:
            options += ['--video', args.video]
        fleet = CrazyflieFleet(args.ids, args.sim, options)
    if not run(fleet, args.seed, args.ids, args.log, args.plot, args.trace):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
