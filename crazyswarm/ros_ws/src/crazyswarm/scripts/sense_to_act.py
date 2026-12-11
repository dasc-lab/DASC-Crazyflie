#!/usr/bin/env python3
"""Sense-to-Act in the measured five-box lab, 90 seconds at 20 Hz.

Run from this directory with NumPy, SciPy, PyYAML and Shapely 2.
    python3 sense_to_act.py --offline --seed 7 --log trial.json --plot allocations.png
    python3 sense_to_act.py --sim --vis null --log sim.json --trace sim.npz --csv sim.csv
    python3 sense_to_act.py --sim --vis null --ids 1 2 4 6 7 8 9
    python3 sense_to_act.py --sim --vis vispy --video trial.mp4
    python3 sense_to_act.py --flight --csv
    python3 sense_to_act.py --flight --log flight.json --csv flight.csv

Seven aircraft serve 16 setpoints. L3 (CF3) and depot D6 are retired.
Positions are in metres. Depots are hover positions.
Simulation and flight match depots to launch pads in crazyflies.yaml by XY.
--ids selects the aircraft in any order. Only --role-ids fixes the mapping
in L1 L2 L4 H1 H2 R1 R2 order. Takeoff, transfer to the depots and return
to the measured launch pads are outside the 90 s mission clock.
Sensing and repair are simulated even on hardware.
The allocator releases repairs only after a Gaussian decision certificate.
Streaming uses world-frame XYZ velocity in m/s with zero yaw rate.
Routes reserve horizontal space even at different altitudes. If the direct
route conflicts, the planner can wait or fly around the other aircraft.
xy_spacing_m sets the planned centre spacing. A transfer starting closer
can open that gap without first reaching the target. It must preserve the
initial gap and respect pair_clearance_m. The trace reports actual spacing.

CSV recording is off by default. Use --csv for a timestamped file in the
current directory, --csv FILE for a chosen path, or --no-csv to turn it off.
The last CSV option wins. --trace is independent.
The CSV has one row per aircraft per sample. elapsed_s uses the swarm
clock. mission_s is the scheduled time during the inspection only.
XYZ and velocities are in the world frame. During high-level takeoff and
landing the reference is the target and velocity command fields are blank.

The simulation checks centre distances, without rotor wash or tracking error.
The measured polygon bounds drone centres in all modes, with no extra inset.
The hover depots are at least 20 cm inside. Landings use the measured pads.
Launch hover_swarm.launch before --flight. A false /swarm/status requests
a routed return.
"""
import argparse
import csv
import json
from contextlib import nullcontext
from datetime import datetime
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.special import ndtr, ndtri
import shapely as geo
import yaml

if not hasattr(geo, 'linestrings'):
    raise ImportError("sense_to_act.py requires Shapely 2 (pip install 'shapely>=2,<3')")

CRAZYFLIES_YAML = Path(__file__).resolve().parents[1] / 'launch' / 'crazyflies.yaml'
CFG = yaml.safe_load("""
# World coordinates in metres. Preserve the measured order of corners, stations and depots.
duration_s: 90
frequency_hz: 20
seed: 7
max_speed_m_s: 0.55
ceiling_m: 2.10
pair_clearance_m: 0.40
xy_spacing_m: 0.50
box_padding_m: 0.20
roof_margin_m: 0.10
side_margin_m: 0.06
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
# Hover above the pads measured in the 04:22:43 run. Z is the flight height.
depots_xyz:
  D1: [-0.523, -1.820, 0.778665]
  D2: [0.154, -1.925, 0.719463]
  D3: [0.979, -1.973, 0.758511]
  D4: [2.301, -0.312, 0.758978]
  D5: [2.578, 0.318, 0.786357]
  D7: [-2.183, 1.442, 0.589171]
  D8: [-2.207, 0.019, 0.66425]
home: {L1: D1, L2: D3, L4: D7, H1: D2, H2: D5, R1: D8, R2: D4}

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
ROOF = PAD + CFG['roof_margin_m']
SIDE = PAD + CFG['side_margin_m']
SPACING = CFG['pair_clearance_m']
XY_SPACING = max(CFG['xy_spacing_m'], SPACING + .012)
WORLD = geo.Polygon(CFG['workspace_xy'])
TOPS = {name: np.array(points) for name, points in CFG['tops'].items()}
FOOTPRINTS = {name: geo.Polygon(top[:, :2]) for name, top in TOPS.items()}
# The highest measured corner conservatively bounds each slightly tilted lid.
SOLIDS = [(poly, TOPS[name][:, 2].max()) for name, poly in FOOTPRINTS.items()]
TARGETS = {key: np.array(v) for key, v in CFG['setpoints_xyz'].items()}
DEPOTS = {key: np.array(v) for key, v in CFG['depots_xyz'].items()}
HOME = CFG['home']
ROBOTS = list(HOME)
FLEET_SIZE = len(ROBOTS)
POINTS = {**DEPOTS, **TARGETS}
JOBS = CFG['jobs']
PRIOR = CFG['prior']
HOMES = np.array([DEPOTS[HOME[r]] for r in ROBOTS])
PAIR_I, PAIR_J = np.triu_indices(len(ROBOTS), 1)
REPAIRERS = [i for i, robot in enumerate(ROBOTS) if robot.startswith('R')]
TIMES = np.arange(STEPS + 1) / HZ


def norm(vector):
    return np.linalg.norm(vector, axis=-1)


def default_ids(selected=None):
    """Match the selected aircraft to depots by pad location, regardless of ID order."""
    config = yaml.safe_load(CRAZYFLIES_YAML.read_text())['crazyflies']
    if selected is not None:
        config = [cf for cf in config if cf['id'] in selected]
        missing = set(selected) - {cf['id'] for cf in config}
        if missing:
            raise ValueError(f"IDs missing from {CRAZYFLIES_YAML.name}: {sorted(missing)}")
    xy = np.array([cf['initialPosition'][:2] for cf in config])
    _, order = linear_sum_assignment(norm(HOMES[:, None, :2] - xy))
    return [int(config[j]['id']) for j in order]


def leg(a, b):
    """Sample a straight segment with a trapezoidal speed profile at 20 Hz."""
    distance = norm(b - a)
    if distance < 1e-9:
        return np.empty((0, 3))
    # Short pad transfers use a triangular profile with the same acceleration
    # as a long leg, instead of trying to reach full speed in a few centimetres.
    ramp = min(.55, np.sqrt(.55 * distance / MAX_SPEED))
    ticks = int(np.ceil(max(2 * ramp, distance / MAX_SPEED + ramp) * HZ))
    duration = ticks / HZ
    t = np.arange(1, ticks + 1) / HZ
    travelled = np.where(t < ramp, t ** 2 / (2 * ramp), t - ramp / 2)
    travelled = np.where(t > duration - ramp, duration - ramp - (duration-t)**2 / (2*ramp), travelled)
    return a + (b-a) * (travelled / (duration-ramp))[:, None]


@lru_cache(None)
def trajectories(source, target):
    return routes(POINTS[source], POINTS[target])


def routes(a, b):
    """Cross padded boxes along a chord. Both altitude profiles must clear traffic in XY."""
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
        # Allow for tracking error on both sides of a crossing. Only trim
        # the extra side margin where a measured setpoint is closer (S15).
        radius = SIDE
        for point in (a, b):
            if point[2] < z + ROOF:
                radius = min(radius, footprint.distance(geo.Point(point[:2])) - .001)
        crossing = line.intersection(footprint.buffer(max(PAD, radius), quad_segs=32))
        if crossing.is_empty:
            continue
        left, right = sorted(line.project(geo.Point(q)) for q in (crossing.coords[0], crossing.coords[-1]))
        barriers.append((left, right, z + ROOF))
    nodes = []
    for left, right, height in sorted(barriers):
        nodes.extend([(left, height), (right, height)])
    # Keep the real endpoints even when a stop is directly over a box.
    nodes = [(0., a[2]), *sorted(nodes), (line.length, b[2])]

    def visible(left, right):
        x, z = left
        y, w = right
        if y == x:
            return x == 0. or x == line.length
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


def lateral_routes(a, b):
    """Try both sides of the chord, including turns near departure and arrival."""
    dx, dy = b[:2] - a[:2]
    length = np.hypot(dx, dy)
    if length < 1e-9:
        return
    normal = np.array([-dy, dx]) / length
    for fraction, offset in ((.5, .72), (.5, 1.22), (.25, .65), (.75, .65)):
        for side in (1, -1):
            via = (1. - fraction) * a + fraction * b
            via[:2] += side * offset * normal
            if not WORLD.covers(geo.LineString([a[:2], via[:2], b[:2]])):
                continue
            point = geo.Point(via[:2])
            for footprint, top in SOLIDS:
                if footprint.distance(point) < SIDE + .005:
                    via[2] = max(via[2], top + ROOF + .005)
            yield np.vstack((routes(a, via)[0], routes(via, b)[0]))


@lru_cache(None)
def detours(source, target):
    return sorted(lateral_routes(POINTS[source], POINTS[target]), key=len)


def closest_between(relative, dimensions=3):
    """Project the relative motion onto each linear 50 ms integration interval."""
    start = relative[:-1, ..., :dimensions]
    change = np.diff(relative[..., :dimensions], axis=0)
    times = -np.sum(start * change, axis=-1) / np.maximum(1e-20, np.sum(change**2, axis=-1))
    fraction = np.clip(times, 0., 1.)
    return norm(start + change * fraction[..., None]), fraction


def separation(t, xyz, dimensions):
    """Closest approach among all robot pairs, with the within-tick minima for plotting."""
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
    inside = geo.covers(WORLD, legs)
    if not inside.all():
        k, i = np.argwhere(~inside)[0]
        raise RuntimeError(f"{ROBOTS[i]} leaves the workspace near "
                           f"({b[k,i,0]:.3f}, {b[k,i,1]:.3f}) m")
    # The lower endpoint altitude and the planar distance give a conservative
    # lower bound, even when their minima occur at different times.
    low = np.minimum(p[:-1, :, 2], p[1:, :, 2])
    gaps = np.stack([np.hypot(geo.distance(legs, poly), np.maximum(0., low-z))
                     for poly, z in SOLIDS])
    box = float(gaps.min())
    if box < PAD:
        j, _, i = np.unravel_index(gaps.argmin(), gaps.shape)
        raise RuntimeError(f"{ROBOTS[i]} clearance to {list(TOPS)[j]} is "
                           f"{box:.3f} m (minimum {PAD:.3f} m)")
    edge = float(geo.distance(legs, WORLD.boundary).min())
    return box, edge


def check_motion(a, b):
    p = np.stack([a, b])
    if not np.isfinite(p).all() or p[..., 2].min() <= 0 or p[..., 2].max() > CFG['ceiling_m']:
        raise RuntimeError("Invalid position or altitude outside the lab")
    distance, _ = closest_between(p[:, PAIR_I] - p[:, PAIR_J])
    if distance.min() < SPACING:
        k = distance.argmin()
        raise RuntimeError(f"{ROBOTS[PAIR_I[k]]}/{ROBOTS[PAIR_J[k]]} separation is "
                           f"{distance.min():.3f} m (minimum {SPACING:.3f} m)")
    clearances(p)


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
        self.phase = np.full((STEPS + 1, FLEET_SIZE), 'rest', dtype='<U10')
        self.task = np.full((STEPS + 1, FLEET_SIZE), '', dtype='<U3')
        self.dest = list(HOME.values())
        self.available = np.zeros(FLEET_SIZE, dtype=int)
        self.arrival = np.zeros(FLEET_SIZE, dtype=int)
        self.work_end = np.zeros(FLEET_SIZE, dtype=int)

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
        """Reserve a route and the final hover against all other aircraft in XY."""
        other = [k for k in range(FLEET_SIZE) if k != i]
        until = max(self.arrival)
        xy = self.position[:, other, :2]
        parked = self.arrival[other] <= t
        stationary = xy[t, parked]
        spacing = np.full(len(other), XY_SPACING)
        if candidates is not None:
            # An initially close pair may separate on its way to the depots.
            # Never plan to squeeze it further or relax spacing for other pairs.
            gaps = norm(self.position[t, i, :2] - xy[t])
            spacing = np.clip(gaps, SPACING, XY_SPACING)

        def conflict(delta, limits=spacing):
            return np.any(delta[..., 0]**2 + delta[..., 1]**2 < limits**2 - 1e-12)

        # Every current reservation ends in a hover until another job is booked.
        if conflict(xy[-1] - POINTS[target][:2]):
            return False

        def options():
            if candidates is None:
                yield from trajectories(self.dest[i], target)
                yield from detours(self.dest[i], target)
            else:
                # A launch pad or an interrupted route can start between waypoints.
                yield from candidates
                yield from lateral_routes(self.position[t, i], POINTS[target])

        best = None
        for route in options():
            if t + len(route) > latest or (best is not None and t + len(route) >= best[0]):
                continue
            if conflict(route[:, None, :2] - stationary, spacing[parked]):
                continue
            for delay in range(0, 5 * HZ + 1, HZ // 5):
                start, end = t + delay, t + delay + len(route)
                if end > latest or (best is not None and end >= best[0]):
                    break
                # Check between samples and keep checking the destination after arrival.
                limit = max(end, until)
                proposed = np.vstack((self.position[t, i, :2], route[:, :2],
                                      np.repeat(route[-1:, :2], limit - end, axis=0)))
                delta = proposed[:, None] - xy[start:limit+1]
                if not conflict(delta) and np.all(closest_between(delta, 2)[0] >= spacing - 1e-12):
                    best = end, start, route
                    break
                if start >= until:
                    break  # All other drones are stationary. Waiting longer cannot help.
            if best is not None and best[1] == t:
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

    def depot_path(self, start):
        """Reserve paths from the launch columns or a mid-mission stop to the depots."""
        plan = Mission(self.seed)
        plan.position[:] = start
        pending = [i for i, home in enumerate(HOMES) if norm(start[i] - home) >= 1e-8]
        while pending:
            blocked = []
            for i in pending:
                chord = geo.LineString([start[i, :2], HOMES[i, :2]])
                if chord.length > 1e-9 and not WORLD.covers(chord):
                    return None
                if not plan.reserve(i, HOME[ROBOTS[i]], 0, candidates=routes(start[i], HOMES[i])):
                    blocked.append(i)
            # A drone that looked parked on another drone's route may now
            # have a departure time. Retry only if a reservation changed.
            if len(blocked) == len(pending):
                return None
            pending = blocked
        return plan.position[:max(plan.arrival)+1]

    def return_plan(self, measured):
        past = self.position[:self.last+1]
        path = self.depot_path(measured)
        return past[::-1] if path is None else path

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

            # Start longer surveys and potential repairs early to leave room
            # for detours and handoffs. Damage is unknown at dispatch.
            costs = np.array([[travel(i, s) for s in sites] for i in free])
            if role == 'L':
                priority = [1.2 * JOBS[s]['repair_s'] + .25 * JOBS[s]['scan_s'] for s in sites]
                costs -= np.rint(HZ * np.array(priority)).astype(int)
            # Prioritize a repair if only one aircraft can still return on time.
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
            # If a chosen site is blocked in XY, try other available jobs
            # before sending a free aircraft back to its depot.
            matches = list(zip(rows, cols))
            alternatives = sorted(np.ndindex(costs.shape), key=costs.__getitem__)
            for row, col in matches + alternatives:
                i, s = free[row], sites[col]
                if self.available[i] > t or s not in self.waiting or costs[row, col] >= 2 * STEPS:
                    continue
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
        self.xyz[t] = measured
        self.last = t
        if t:
            for i in np.flatnonzero(self.work_end == t):
                self.complete(i, t)
            if t < STEPS:
                self.dispatch_ready(t)

    def dispatch_ready(self, t):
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
            if not len(p) or self.dest[i] != HOME[r] or self.arrival[i] > n:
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
                    planned_xy_spacing_m=XY_SPACING,
                    sensing_low_s=duty['L'], sensing_high_s=duty['H'], repair_s=duty['R'],
                    concurrent_service_s=float(np.all(self.phase[:n, REPAIRERS] == 'repair', axis=1).sum()/HZ),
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
                 and None not in returns and np.all(self.available <= n)
                 and near['xyz_m'] >= SPACING and horizontal['xy_m'] >= XY_SPACING - 1e-6 and box >= PAD
                 and p[..., 2].min() > 0 and p[..., 2].max() <= CFG['ceiling_m'])
        data.update(passed=bool(valid), closest_3d=near, closest_horizontal=horizontal,
                    min_pair_m=near['xyz_m'], minimum_pair_m=near['xyz_m'],
                    min_box_clearance_lower_bound_m=box, min_boundary_m=edge,
                    minimum_clearance_m=min(box, edge), max_speed_m_s=speed,
                    max_tracking_error_m=float(norm(p - self.position[:n+1]).max()),
                    final_depot_error_m=float(norm(p[-1] - HOMES).max()))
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


class TrajectoryCSV:
    """Stream rows during the run so an interrupted trial is still usable."""

    def __init__(self, stream, ids, mode, start):
        self.stream = stream
        self.writer = csv.writer(stream)
        self.ids = ids
        self.mode = mode
        self.start = start
        self.sample = 0
        self.writer.writerow(['mode', 'sample', 'elapsed_s', 'mission_s', 'cf_id', 'robot',
                              'depot', 'stage', 'phase', 'target', 'x_m', 'y_m', 'z_m',
                              'ref_x_m', 'ref_y_m', 'ref_z_m',
                              'cmd_vx_m_s', 'cmd_vy_m_s', 'cmd_vz_m_s'])

    def record(self, now, stage, positions, reference, velocity=None, mission=None, tick=None):
        if self.writer is None:
            return
        elapsed = round(now - self.start, 6)
        time_s = tick / HZ if tick is not None else ''
        try:
            for i, (robot, cf_id) in enumerate(zip(ROBOTS, self.ids)):
                phase = mission.phase[tick, i] if mission is not None else stage
                target = mission.task[tick, i] if mission is not None else ''
                cmd = velocity[i] if velocity is not None else ('', '', '')
                self.writer.writerow([self.mode, self.sample, elapsed, time_s, cf_id, robot,
                                      HOME[robot], stage, phase, target, *positions[i], *reference[i], *cmd])
            self.sample += 1
            if self.sample % HZ == 0:
                self.stream.flush()
        except OSError as exc:
            # A full disk must not interrupt control or prevent landing.
            self.writer = None
            print(f"CSV recording stopped: {exc}", flush=True)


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
        self.takeoff_complete = False
        self.next_step = None
        self.last_error = None
        self.error_rate = np.zeros_like(HOMES)
        self.recovering = False
        self.recorder = None
        self.swarm = ExperimentSwarm(crazyflies_yaml=str(CRAZYFLIES_YAML), args=options)
        self.clock = self.swarm.timeHelper
        self.cfs = [self.swarm.allcfs.crazyfliesById[i] for i in ids]
        if sim:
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
        p = np.array([cf.position() for cf in self.cfs], dtype=float)
        if p.shape != HOMES.shape or not np.isfinite(p).all():
            raise RuntimeError("Invalid fleet positions")
        return p

    def wait_high_level(self, duration, stage, goal):
        """Sample onboard maneuvers without sending low-level setpoints."""
        if self.recorder is None:
            self.clock.sleep(duration)
            return
        start = self.time()
        for k in range(round(duration * HZ)):
            now = self.time()
            if not self.sim and now >= start + duration:
                break
            self.recorder.record(now, stage, self.positions(), goal)
            delay = 1. / HZ if self.sim else start + (k+1)/HZ - self.time()
            if delay > 0:
                self.clock.sleep(delay)

    def takeoff(self, mission):
        # Each pad can have its own elevation and XY offset from the depot.
        # Plan only the horizontal transfer after the vertical takeoff.
        self.pads = self.positions()
        hover = np.column_stack([self.pads[:, :2], HOMES[:, 2]])
        self.approach = mission.depot_path(hover)
        if self.approach is None:
            if self.recorder:
                self.recorder.record(self.time(), 'preflight', self.pads, HOMES)
            raise RuntimeError(self.depot_failure())
        self.approach_step = 0
        colors = {'L': (.86, .15, .19), 'H': (1., .77, .12), 'R': (.09, .67, .39)}
        for cf, robot in zip(self.cfs, ROBOTS):
            self.check_operator()
            cf.setLEDColor(*colors[robot[0]])
        self.check_operator()
        self.swarm.airborne = True
        for cf, home in zip(self.cfs, HOMES):
            cf.takeoff(targetHeight=float(home[2]), duration=2.5)
        self.wait_high_level(3., 'takeoff', hover)
        self.takeoff_complete = True
        self.transfer_to(len(self.approach) - 1)
        self.settle(HOMES, 'to_depot')

    def depot_failure(self):
        """Explain a failed reservation using the measured poses, before takeoff."""
        xy = self.pads[:, :2]
        for cf, point in zip(self.cfs, xy):
            if not WORLD.covers(geo.Point(point)):
                return (f"CF{cf.id} measured at ({point[0]:.4f}, {point[1]:.4f}) m is "
                        f"{geo.Point(point).distance(WORLD):.4f} m outside the workspace")
        gaps = norm(xy[PAIR_I] - xy[PAIR_J])
        k = gaps.argmin()
        if gaps[k] < SPACING:
            return (f"CF{self.cfs[PAIR_I[k]].id} and CF{self.cfs[PAIR_J[k]].id} start "
                    f"{gaps[k]:.3f} m apart in XY, below the {SPACING:.3f} m minimum")
        mapping = ', '.join(f"CF{cf.id} → {HOME[r]}" for cf, r in zip(self.cfs, ROBOTS))
        return f"Depot transfer blocked for {mapping}. Check measured pad positions and role assignments."

    def transfer_to(self, end):
        """Reverse the executed approach to return to each original launch column."""
        while self.approach_step != end:
            i = self.approach_step
            j = i + (1 if end > i else -1)
            self.track(self.positions(), self.approach[i], self.approach[j],
                       'to_depot' if j > i else 'to_pad')
            self.approach_step = j

    def command(self, u):
        for cf, xyz in zip(self.cfs, u):
            self.check_operator()
            cf.cmdVelocityWorld(xyz, yawRate=0.)

    def step(self):
        if self.sim:
            self.clock.sleepForRate(HZ)
            return
        # A missed ROS rate deadline must not compress the next few setpoints.
        now = self.time()
        if self.next_step is None or now - self.next_step > .5 / HZ:
            self.next_step = now
        self.next_step += 1. / HZ
        self.clock.sleep(self.next_step - now)

    def settle(self, goal, stage):
        # Let short transfers brake before starting the mission or handing
        # control back to the onboard landing trajectory. No arrival gate.
        for _ in range(HZ // 2):
            self.track(self.positions(), goal, goal, stage)

    def land(self):
        self.transfer_to(0)
        # A stop during onboard takeoff must not command a climb back to
        # hover height. Only brake if we have actually been streaming.
        if self.takeoff_complete:
            self.settle(self.approach[0], 'to_pad')
        # A later return request is already being fulfilled by this descent.
        self.recovering = True
        # Explicit handoff from streaming to onboard high-level commands.
        self.command(np.zeros_like(HOMES))
        for cf in self.cfs:
            self.check_operator()
            cf.notifySetpointsStop(remainValidMillisecs=100)
        self.clock.sleep(3 * (1. / HZ))
        goals = self.pads.copy()
        goals[:, 2] += .04
        for cf, goal in zip(self.cfs, goals):
            self.check_operator()
            cf.land(targetHeight=float(goal[2]), duration=3.)
        # The simulated firmware enters IDLE at the trajectory endpoint. Its
        # position is undefined if the simulator advances HIGH_POLY past it.
        self.wait_high_level(3. if self.sim else 3.5, 'landing', goals)
        if self.sim:
            for cf in self.cfs:
                cf.stop()
        self.swarm.airborne = False
        if self.recorder:
            self.recorder.record(self.time(), 'landed', self.positions(), goals)

    def track(self, p, start, end, stage='recovery', mission=None, tick=None):
        # Damp overshoot when the reference brakes but the aircraft is still
        # moving. Filter the error derivative to reduce motion capture noise.
        error = start - p
        if self.last_error is None:
            self.error_rate.fill(0.)
        else:
            self.error_rate = .5 * self.error_rate + .5 * HZ * (error - self.last_error)
        self.last_error = error
        u = HZ * (end - start) + 3. * error + .5 * self.error_rate
        u *= np.minimum(1., MAX_SPEED / np.maximum(norm(u), 1e-9))[:, None]
        try:
            check_motion(p, p + u / HZ)
        except RuntimeError:
            if self.recorder:
                self.recorder.record(self.time(), 'blocked', p, start, mission=mission, tick=tick)
            raise
        self.command(u)
        if self.recorder:
            self.recorder.record(self.time(), stage, p, start, u, mission, tick)
        self.step()

    def recover(self, mission):
        """Return together using the same geometry and separation checks."""
        if not self.swarm.airborne:
            return
        self.recovering = True
        print("Returning to the launch pads.", flush=True)
        self.command(np.zeros_like(HOMES))
        # A stop during takeoff/transfer only reverses the part already flown.
        returning = mission.last >= 0 and self.approach_step == len(self.approach) - 1
        while True:
            try:
                if returning:
                    # Replan from the latest measured poses after any hold.
                    p = self.positions()
                    check_motion(p, p)
                    path = mission.return_plan(p)
                    self.last_error = None
                    for start, end in zip(path, path[1:]):
                        if not np.array_equal(start, end):
                            self.track(self.positions(), start, end)
                    returning = False
                self.land()
                return
            except SwarmShutdown:
                raise
            except Exception as exc:
                if self.sim:
                    raise
                print("Holding for fresh poses and a clear return path: {}".format(exc), flush=True)
                self.last_error = None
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
    for row in range(1, len(robots)):
        if robots[row][0] != robots[row-1][0]:
            ax.axhline(row - .5, color=GRID, lw=1)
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
    sep.axhline(XY_SPACING, color='#8358A7', lw=1.2, ls=(0,(3,3)), label=f'XY target  {XY_SPACING:.2f} m')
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
    fig.legend([lines[j] for j in (1,0,3,2)], [names[j] for j in (1,0,3,2)], ncol=4, frameon=False,
               bbox_to_anchor=(.95,.326),loc='center right',fontsize=10.4,labelcolor=INK,handlelength=2.6)
    fig.text(.03,.013, f"Source   /   {HZ} Hz mission trace, including closest approaches between samples. "
             f"Each curve tracks the smallest distance across all {len(ROBOTS)*(len(ROBOTS)-1)//2} pairs.", fontsize=9.7,color=MUTED)
    fig.savefig(path,dpi=180)
    # Keep a standalone vector timeline for slides and papers.
    fig.savefig(path.with_suffix('.svg'),bbox_inches=Bbox.from_extents(0, .346*8.65, 14.8, 8.65))
    plt.close(fig)


def execute(mission, fleet, recorder=None):
    """Advance the scheduler once per feedback sample, in all three modes."""
    # Build the first reservations on the ground, before velocity streaming.
    mission.dispatch_ready(0)
    if fleet is None:
        for t in range(STEPS + 1):
            mission.tick(t, mission.position[t])
            if recorder:
                p = mission.position[t]
                u = (mission.position[t+1] - p) * HZ if t < STEPS else None
                recorder.record(t/HZ, 'mission', p, p, u, mission, t)
        return
    fleet.recorder = recorder
    fleet.takeoff(mission)
    for t in range(STEPS + 1):
        p = fleet.positions()
        previous = mission.xyz[t-1] if t else p
        try:
            check_motion(previous, p)
        except RuntimeError:
            if recorder:
                recorder.record(fleet.time(), 'blocked', p, mission.position[t], mission=mission, tick=t)
            raise
        mission.tick(t, p)
        if t < STEPS:
            fleet.track(p, mission.position[t], mission.position[t+1], 'mission', mission, t)
        elif recorder:
            recorder.record(fleet.time(), 'mission', p, mission.position[t], mission=mission, tick=t)
    if np.allclose(mission.position[-1], HOMES):
        fleet.land()
    else:
        fleet.recover(mission)


def run(fleet, seed, ids, log=None, plot=None, trace=None, csv_file=None):
    mission = Mission(seed)
    started = fleet.time() if fleet else 0.
    mode = 'offline' if fleet is None else ('sim' if fleet.sim else 'flight')
    recorder = TrajectoryCSV(csv_file, ids, mode, started) if csv_file else None
    result = 'interrupted'
    try:
        execute(mission, fleet, recorder)
        result = 'completed'
    except SwarmShutdown:
        result = 'swarm_shutdown'
        raise
    except (Exception, KeyboardInterrupt) as exc:
        if isinstance(exc, OperatorStop):
            result = 'operator_stop'
        if fleet:
            print(f"Mission stopped: {exc}", flush=True)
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
    roster = parser.add_mutually_exclusive_group()
    roster.add_argument('--ids', type=int, nargs=FLEET_SIZE, metavar='ID',
                        help='select aircraft in any order and match their YAML pads to depots')
    roster.add_argument('--role-ids', type=int, nargs=FLEET_SIZE, metavar='ID',
                        help='assign IDs explicitly in L1 L2 L4 H1 H2 R1 R2 order')
    parser.add_argument('--seed', type=int, default=CFG['seed'])
    parser.add_argument('--log', type=Path,
                        help='write decisions, service and per-ID workload as JSON')
    parser.add_argument('--plot', type=Path, help='write chart.png and the allocation timeline as chart.svg')
    parser.add_argument('--trace', type=Path, help='write measured positions, phases and setpoints as NPZ')
    parser.add_argument('--csv', nargs='?', type=Path, metavar='FILE',
                        const=Path(datetime.now().strftime('trajectories_%Y%m%d_%H%M%S_%f.csv')),
                        help='record per-drone trajectories to FILE or a timestamped CSV')
    parser.add_argument('--no-csv', dest='csv', action='store_const', const=None,
                        help='disable CSV recording (default)')
    # These options are forwarded to the repository simulator.
    parser.add_argument('--vis', choices=('mpl', 'vispy', 'null'), default='mpl')
    parser.add_argument('--video', help='Crazyswarm simulator video path (vispy backend)')
    args = parser.parse_args()
    if args.role_ids is not None:
        args.ids = args.role_ids
    elif args.offline and not CRAZYFLIES_YAML.is_file():
        # Keep the ideal model usable as a standalone script outside ROS.
        lab_ids = (4, 7, 8, 6, 2, 9, 1)
        if args.ids is not None and set(args.ids) != set(lab_ids):
            parser.error('use --role-ids for custom IDs without crazyflies.yaml')
        args.ids = lab_ids
    else:
        try:
            args.ids = default_ids(args.ids)
        except ValueError as exc:
            parser.error(str(exc))
    if len(set(args.ids)) != FLEET_SIZE or any(i < 0 or i > 255 for i in args.ids):
        parser.error(f'expected {FLEET_SIZE} distinct radio IDs in [0, 255]')
    if args.seed < 0:
        parser.error('seed must be nonnegative')
    if args.video and not (args.sim and args.vis == 'vispy'):
        parser.error('--video requires --sim --vis vispy')
    if args.plot and args.plot.suffix.lower() != '.png':
        parser.error('--plot requires a .png file')
    if args.trace and args.trace.suffix != '.npz':
        parser.error('--trace requires a .npz file')
    outputs = [path for path in (args.log, args.plot, args.trace, args.csv) if path]
    if args.plot:
        outputs.append(args.plot.with_suffix('.svg'))
    if args.video:
        outputs.append(Path(args.video))
    if any(not path.parent.is_dir() or path.is_dir() for path in outputs):
        parser.error('output paths must be files in existing directories')
    if len({path.resolve() for path in outputs}) != len(outputs):
        parser.error('output paths must be distinct')
    print('  '.join(f'{role}=CF{cf_id}' for role, cf_id in zip(ROBOTS, args.ids)), flush=True)
    if args.csv:
        print(f"Recording trajectories to {args.csv.resolve()}", flush=True)
    fleet = None
    if not args.offline:
        options = ['--sim', '--vis', args.vis, '--dt', str(1. / HZ)] if args.sim else []
        if args.video:
            options += ['--video', args.video]
        fleet = CrazyflieFleet(args.ids, args.sim, options)
    with (args.csv.open('w', newline='', encoding='utf-8') if args.csv else nullcontext()) as stream:
        if not run(fleet, args.seed, args.ids, args.log, args.plot, args.trace, stream):
            raise SystemExit(1)


if __name__ == '__main__':
    main()
