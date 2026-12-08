#!/usr/bin/env python3
"""Eight-Crazyflie indoor inspection and repair experiment, in the lab world frame.

From this scripts directory:
    python3 sense_to_act.py --offline --seed 7 --log trial.json
    python3 sense_to_act.py --sim --vis null --seed 7 --log sim.json
    python3 sense_to_act.py --flight --ids 1 2 3 4 6 7 9 10 --log flight.json

For flight, launch the repository's hover_swarm.launch with exactly these eight
IDs enabled, matching the physical floor pads to their configured Vicon poses.
The ID order is four scouts, two high-resolution sensors, then two repairers.
PADS gives the simulated floor layout. On hardware the measured launch columns
must be free and separated. Build the three boxes at BOXES (metres, z up).
Flight uses live localization but emulates the scalar damage sensor and repair
dwell. Sensing is range-gated, independent of heading. World XYZ velocity is in
m/s, yaw rate is zero. A false /swarm/status requests a routed return to the
pads. The lab radio emergency and the repository ROS shutdown handler remain
available. JSON event times are seconds since inspection began.
"""
import argparse
import json
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.special import ndtr, ndtri


IDS = (1, 2, 3, 4, 6, 7, 9, 10)
ROLES = ('scout',) * 4 + ('high',) * 2 + ('repair',) * 2
RATES = np.array([0.45] * 4 + [2.25] * 2)
PADS = np.array([[-1.38, -.79], [.84, -1.39], [1.31, .70], [-.90, 1.23],
                 [-1.44, .83], [1.38, -.85], [-.96, -1.40], [.93, 1.28]])
HOMES = np.array([[-1.39, -1.23, .53], [.98, -1.38, .43], [1.29, 1.07, .42],
                  [-1.17, 1.22, .40], [-1.37, 1.16, 1.48], [1.28, -1.35, 1.53],
                  [-1.44, -1.41, 1.37], [1.32, 1.25, 1.36]])
LIMITS = np.array([[-1.85, -1.85, 0.], [1.75, 1.65, 2.10]])
BOXES = np.array([[[-.04, -.76, 0.], [.68, .62, 1.193]],
                  [[-.84, -.76, 0.], [-.04, -.12, 1.193]],
                  [[-.84, -.12, 0.], [-.04, .62, .773]]])
# Marker on the prop, outward face expressed as viewing yaw, truth, service s.
FIXTURES = [
    ('W1', (-.84, -.59, .605), 0, 2.55, 12),
    ('S1', (.49, -.76, .588), 90, 2.30, 14),
    ('E1', (.68, .44, .613), 180, 2.45, 13),
    ('N1', (-.50, .62, .529), 270, -2.00, 12),
    ('W2', (-.84, -.27, 1.050), 0, -.50, 12),
    ('S2', (-.10, -.76, 1.025), 90, -.65, 12),
    ('E2', (.68, -.04, 1.033), 180, -.55, 12),
    ('N2', (.10, .62, 1.067), 270, 2.20, 15),
    ('W3', (-.84, .39, .487), 0, 2.10, 14),
    ('S3', (-.60, -.76, .470), 90, 2.45, 13),
    ('E3', (.68, -.54, .479), 180, 2.20, 15),
    ('N3', (.52, .62, .470), 270, -.45, 12),
    ('D1', (-.04, .55, 1.100), 0, 1.52, 18),
    ('D2', (-.79, -.12, 1.142), 270, .54, 16),
    ('D3', (.60, -.76, 1.159), 90, 1.60, 18),
    ('D4', (.68, .52, 1.176), 180, .48, 16),
]
NAMES = [f[0] for f in FIXTURES]
MARKERS = np.array([f[1] for f in FIXTURES])
YAW = np.deg2rad([f[2] for f in FIXTURES])
VIEWS = MARKERS - .37 * np.column_stack((np.cos(YAW), np.sin(YAW), np.zeros(len(YAW))))
TRUTH = np.array([f[3] for f in FIXTURES])
SERVICE = np.array([f[4] for f in FIXTURES])
PAIR_I, PAIR_J = np.array(list(combinations(range(8), 2))).T
CLEARANCE, SEPARATION = .26, .42
OVERFLIGHT, STAGE_Z, SPEED, HZ = 1.60, .52, .45, 20
RANGE, DWELL_CAP, HORIZON = .19, 60., 30.
CERT_Z = ndtri(.90)


def norm(a):
    return np.linalg.norm(a, axis=-1)


def box_gaps(p):
    """Signed distance along each separating axis, positive outside."""
    return np.maximum(BOXES[:, 0] - p[:, None], p[:, None] - BOXES[:, 1])


def geometry(p):
    pairs = norm(p[PAIR_I] - p[PAIR_J])
    walls = np.minimum(p - LIMITS[0], LIMITS[1] - p)
    return float(pairs.min()), float(min(walls.min(), box_gaps(p).max(axis=2).min()))


def check_pads(p):
    if p.shape != (8, 3) or not np.isfinite(p).all() or np.any(abs(p[:, 2]) > .12):
        raise ValueError("Expected eight measured floor positions within 0.12 m of z=0")
    staged = p.copy()
    staged[:, 2] = STAGE_Z
    distance, clearance = geometry(staged)
    if distance < SEPARATION + .06 or clearance < CLEARANCE + .02:
        raise ValueError("Launch columns need 0.48 m between centres and 0.28 m from props/walls")
    return staged


def intersects_box(a, b):
    """Slab test on the complete segment against each inflated box."""
    delta = b - a
    parallel = abs(delta) < 1e-10
    lo, hi = BOXES[:, 0] - .27, BOXES[:, 1] + .27
    outside = (parallel & ((a < lo) | (a > hi))).any(axis=1)
    t0, t1 = (lo - a) / np.where(parallel, 1., delta), (hi - a) / np.where(parallel, 1., delta)
    entry = np.maximum(0., np.where(parallel, -np.inf, np.minimum(t0, t1)).max(axis=1))
    leave = np.minimum(1., np.where(parallel, np.inf, np.maximum(t0, t1)).min(axis=1))
    return np.any(~outside & (entry <= leave))


class Motion:
    """Route above the boxes as needed, then filter xdot = u in world XYZ."""

    def __init__(self):
        self.goals = np.full((8, 3), np.nan)
        self.routes = [[] for _ in range(8)]
        self.min_pair = self.min_clearance = np.inf

    def velocity(self, p, goals):
        distance, clearance = geometry(p)
        self.min_pair = min(self.min_pair, distance)
        self.min_clearance = min(self.min_clearance, clearance)
        if distance < SEPARATION - .001 or clearance < CLEARANCE - .001:
            raise RuntimeError("Measured separation or lab clearance below the flight envelope")
        waypoints = []
        for i, (start, goal) in enumerate(zip(p, goals)):
            reroute = len(self.routes[i]) == 1 and intersects_box(start, goal)
            if not np.array_equal(goal, self.goals[i]) or reroute:
                route = []
                if intersects_box(start, goal):
                    route = [np.r_[start[:2], OVERFLIGHT], np.r_[goal[:2], OVERFLIGHT]]
                self.routes[i] = route + [goal.copy()]
                self.goals[i] = goal
            route = self.routes[i]
            # Leave an intermediate waypoint as soon as line of sight to the
            # next leg opens. Two nearby work poses can share an overflight
            # column without both vehicles having to occupy its centre.
            while len(route) > 1 and (norm(route[0] - start) < .055
                                      or not intersects_box(start, route[1])):
                route.pop(0)
            waypoints.append(route[0])
        error = np.array(waypoints) - p
        velocity = error * np.minimum(1.6, SPEED / np.maximum(norm(error), 1e-9))[:, None]
        return self.filter(p, velocity)

    @staticmethod
    def filter(p, velocity):
        # A supporting face keeps each centre outside each expanded box. Bounds
        # on individual components also keep centres inside the six room walls.
        alpha = 1.3
        pad = CLEARANCE + .008
        lower, upper = alpha * (LIMITS[0] + pad - p), alpha * (LIMITS[1] - pad - p)
        gaps = box_gaps(p)
        axes = gaps.argmax(axis=2)
        for i, k in np.ndindex(axes.shape):
            axis = axes[i, k]
            gap = gaps[i, k, axis] - pad
            if p[i, axis] < BOXES[k, 0, axis]:
                upper[i, axis] = min(upper[i, axis], alpha * gap)
            else:
                lower[i, axis] = max(lower[i, axis], -alpha * gap)
        offsets = p[PAIR_I] - p[PAIR_J]
        distances = norm(offsets)
        normals = offsets / distances[:, None]
        required = -alpha * (distances - SEPARATION - .016)

        # A small tangential component lets two converging vehicles pass when
        # their direct velocity vectors would otherwise cancel at the barrier.
        relative = velocity[PAIR_I] - velocity[PAIR_J]
        closing = -np.einsum('ij,ij->i', normals, relative)
        for k in np.flatnonzero((distances < .72) & (closing > .05)):
            n = normals[k]
            tangent = np.cross(n, [0., 0., 1.])
            if norm(tangent) < .25:
                tangent = np.cross(n, [1., 0., 0.])
            side = .18 * tangent / norm(tangent)
            velocity[PAIR_I[k]] += side
            velocity[PAIR_J[k]] -= side

        # Alternating projections on the world/box, speed and pair half-spaces.
        for _ in range(45):
            velocity = np.clip(velocity, lower, upper)
            velocity *= np.minimum(1., SPEED / np.maximum(norm(velocity), 1e-9))[:, None]
            slack = np.einsum('ij,ij->i', normals, velocity[PAIR_I] - velocity[PAIR_J]) - required
            if slack.min() >= -1e-6 and np.all(velocity >= lower-1e-6) and np.all(velocity <= upper+1e-6):
                return velocity
            for k in np.flatnonzero(slack < -1e-6):
                i, j = PAIR_I[k], PAIR_J[k]
                shortfall = required[k] - normals[k].dot(velocity[i] - velocity[j])
                correction = .5 * max(0., shortfall) * normals[k]
                velocity[i] += correction
                velocity[j] -= correction
        # If the inner buffer projections have not converged, shrink the
        # command along its ray to satisfy the physical separation barriers.
        # Zero is feasible for every physical wall/box and speed constraint.
        velocity = np.clip(velocity, np.minimum(lower, 0.), np.maximum(upper, 0.))
        velocity *= np.minimum(1., SPEED / np.maximum(norm(velocity), 1e-9))[:, None]
        closing = -np.einsum('ij,ij->i', normals, velocity[PAIR_I] - velocity[PAIR_J])
        moving = closing > 1e-9
        if moving.any():
            safe_fraction = alpha * (distances[moving] - SEPARATION) / closing[moving]
            velocity *= np.clip(safe_fraction.min(), 0., 1.)
        return velocity


def bounds(variance, decision_z):
    sigma = np.sqrt(variance)
    boundary = 1. + decision_z * sigma
    return np.minimum(1., boundary) - CERT_Z * sigma, np.maximum(1., boundary) + CERT_Z * sigma


class Mission:
    def __init__(self, seed, ids):
        self.ids = ids
        self.rng = np.random.default_rng(seed)
        n = len(FIXTURES)
        self.info = np.full(n, 1. / 1.5)
        self.mean = np.ones(n)
        self.decision = ['sense'] * n
        self.queues = [[] for _ in range(8)]
        self.dwell = np.zeros((8, n))
        self.service = np.zeros(n)
        self.quota = np.zeros(n)
        self.completed = set()
        self.events = []
        self.next_plan = 0.

    def classify(self, now, p):
        travel = norm(p[6:, None] - MARKERS).min(axis=0)
        decision_z = ndtri((SERVICE + .01 * travel + 10.) / 210.)
        lo, hi = bounds(1. / self.info, decision_z)
        sensed = self.dwell[:6].sum(axis=0)
        for j in range(len(FIXTURES)):
            if self.decision[j] != 'sense':
                continue
            if self.mean[j] >= hi[j]:
                action = 'repair'
            elif self.mean[j] <= lo[j]:
                action = 'clear'
            elif sensed[j] >= DWELL_CAP - 1e-7:
                action = 'forced_repair'
            else:
                continue
            self.decision[j] = action
            self.events.append(dict(t=round(now, 3), poi=NAMES[j], decision=action))
            if action != 'clear':
                def repair_cost(i):
                    queue = self.queues[i]
                    load = sum(SERVICE[k] - self.service[k] for k in queue)
                    end = VIEWS[queue[-1]] if queue else p[i]
                    return load, norm(end - VIEWS[j]), i
                robot = min((6, 7), key=repair_cost)
                self.queues[robot].append(j)

        pending = [j for j, action in enumerate(self.decision) if action == 'sense']
        if not pending:
            self.queues[:6] = [[] for _ in RATES]
            return
        # Gaussian predictive probability of a decisive posterior after k more
        # scout measurement-seconds. Divide one horizon of team information
        # among unresolved sites, weighting inversely by their ideal demand.
        increments = RATES.min() * np.arange(1, 61)
        ideal = []
        for j in pending:
            future_var = 1. / (self.info[j] + increments)
            spread = np.sqrt(1. / self.info[j] - future_var)
            lower, upper = bounds(future_var, decision_z[j])
            success = ndtr((lower-self.mean[j])/spread) + ndtr((self.mean[j]-upper)/spread)
            hits = np.flatnonzero(success >= .90)
            ideal.append(increments[hits[0]] if hits.size else increments[-1])
        weights = 1. / np.array(ideal)
        share = HORIZON * sum(RATES) * weights / weights.sum()
        required = np.minimum(np.minimum(ideal, share), (DWELL_CAP-sensed[pending])*max(RATES))
        self.allocate(p, dict(zip(pending, required)))

    def allocate(self, p, required):
        # Keep ongoing acquisitions on their aircraft. Assign the remaining
        # demands longest first, preferring a scout that fits the horizon.
        loads = np.zeros(6)
        ends = p[:6].copy()
        previous = [queue[0] if queue else None for queue in self.queues[:6]]
        detail_owners = {j: i for i in (4, 5) for j in self.queues[i]
                         if NAMES[j].startswith('D')}
        self.queues[:6] = [[] for _ in RATES]

        def assign(i, j):
            seconds = min(HORIZON, 3. * np.ceil(required[j] / RATES[i] / 3.))
            self.quota[j] = seconds
            loads[i] += seconds
            ends[i] = VIEWS[j]
            self.queues[i].append(j)

        retained = set()
        for i, j in enumerate(previous):
            if j in required and (i < 4 or NAMES[j].startswith('D') or norm(p[i] - VIEWS[j]) <= RANGE):
                assign(i, j)
                retained.add(j)
        for j in sorted(required.keys() - retained, key=lambda k: (not NAMES[k].startswith('D'), -required[k], k)):
            if j in detail_owners:
                allowed = (detail_owners[j],)
            else:
                allowed = range(4, 6) if NAMES[j].startswith('D') else range(6)

            def score(i):
                load = loads[i] + min(HORIZON, 3. * np.ceil(required[j] / RATES[i] / 3.))
                return (load > HORIZON, i >= 4 if load <= HORIZON else False,
                        load, norm(ends[i] - VIEWS[j]), i)
            assign(min(allowed, key=score), j)

    def targets(self):
        return np.array([VIEWS[q[0]] if q else HOMES[i] for i, q in enumerate(self.queues)])

    def advance(self, now, dt, old, p):
        # Credit only the previous target and intervals bracketed by two valid
        # in-range samples. No noise, observations or service during transit.
        for i, q in enumerate(self.queues):
            if not q or dt <= 0. or dt > .20:
                continue
            j = q[0]
            if max(norm(old[i]-VIEWS[j]), norm(p[i]-VIEWS[j])) > RANGE:
                continue
            if i < 6:
                dwell = min(dt, self.quota[j], DWELL_CAP-self.dwell[:6, j].sum())
                if dwell > 1e-9:
                    info = RATES[i] * dwell
                    measurement = self.rng.normal(TRUTH[j], 1. / np.sqrt(info))
                    self.info[j] += info
                    self.mean[j] += info * (measurement - self.mean[j]) / self.info[j]
                    self.dwell[i, j] += dwell
                    self.quota[j] -= dwell
                if self.quota[j] < 1e-7 or self.dwell[:6, j].sum() >= DWELL_CAP-1e-7:
                    q.pop(0)
            else:
                dwell = min(dt, SERVICE[j] - self.service[j])
                self.service[j] += dwell
                self.dwell[i, j] += dwell
                if self.service[j] >= SERVICE[j] - 1e-7:
                    self.completed.add(j)
                    self.events.append(dict(t=round(now, 3), poi=NAMES[j], repaired_by=self.ids[i]))
                    q.pop(0)
        if now + 1e-8 >= self.next_plan:
            self.classify(now, p)
            self.next_plan = now + 10.

    def finished(self):
        return 'sense' not in self.decision and not any(self.queues[6:])


class OfflineFleet:
    """Deterministic position integration for exercising the same control loop."""

    def __init__(self):
        self.p = np.column_stack((PADS, np.zeros(8)))
        self.t = 0.
        self.u = np.zeros_like(self.p)

    def time(self):
        return self.t

    def positions(self):
        return self.p.copy()

    def takeoff(self):
        self.p[:, 2] = STAGE_Z

    def command(self, u):
        self.u = u

    def step(self):
        self.p += self.u / HZ
        self.t += 1. / HZ

    def land(self):
        self.p[:, 2] = .04


class OperatorStop(RuntimeError):
    """The operator requested a controlled return to the pads."""


class SwarmShutdown(RuntimeError):
    """The ROS shutdown handler owns the vehicles."""


class CrazyflieFleet:
    def __init__(self, ids, sim, options):
        import yaml
        from pycrazyswarm import Crazyswarm

        class ExperimentSwarm(Crazyswarm):
            airborne = False
            shutting_down = False

            def status_update(self, msg):
                # A single thread owns all mission and return setpoints. The
                # stock formation return is planar and has no model of our prop.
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
            check_pads(np.array([row['initialPosition'] for row in config], dtype=float))
        config = yaml.safe_dump(dict(crazyflies=config), default_flow_style=False)
        self.swarm = ExperimentSwarm(crazyflies_yaml=config, args=options)
        self.clock = self.swarm.timeHelper
        self.cfs = [self.swarm.allcfs.crazyfliesById[i] for i in ids]
        if not sim:
            configured = np.array([cf.initialPosition for cf in self.cfs])
            if np.max(norm(self.positions() - configured)) > .12:
                raise ValueError("Measured launch positions must match the configured IDs and pads")
        elif hasattr(self.clock.visualizer, 'ax'):
            ax = self.clock.visualizer.ax
            for low, high in BOXES:
                ax.bar3d(*low, *(high - low), color='tan', alpha=.4)
            ax.scatter(*MARKERS.T, color='black', marker='x')
            ax.set(xlim=LIMITS[:, 0], ylim=LIMITS[:, 1], zlim=LIMITS[:, 2])
        elif hasattr(self.clock.visualizer, 'view'):
            from vispy import scene
            from vispy.visuals.transforms import STTransform

            parent = self.clock.visualizer.view.scene
            for low, high in BOXES:
                dx, dy, dz = high - low
                # VisPy's height is world z and depth is world y.
                prop = scene.visuals.Box(width=dx, height=dz, depth=dy,
                                         color='tan', parent=parent)
                prop.transform = STTransform(translate=(low + high) / 2.)
            markers = scene.visuals.Markers(parent=parent)
            markers.set_data(MARKERS, face_color='black', size=6)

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
        colors = {'scout': (.12, .8, .8), 'high': (.45, .48, 1.), 'repair': (1., .45, .12)}
        for cf, role in zip(self.cfs, ROLES):
            self.check_operator()
            cf.setLEDColor(*colors[role])
        self.check_operator()
        self.swarm.airborne = True
        self.swarm.allcfs.takeoff(targetHeight=STAGE_Z, duration=2.5)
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

    def recover(self, pads, motion):
        if not self.swarm.airborne:
            return
        self.recovering = True
        print("Returning to the launch pads on fresh position feedback.", flush=True)
        while True:
            try:
                move_group(self, motion, pads)
                self.land()
                return
            except SwarmShutdown:
                raise
            except Exception as exc:
                if self.sim:
                    raise
                # Lost Vicon or an obstructed route: clear the last translation
                # immediately and retry with fresh poses. ROS shutdown preempts.
                print("Holding for recovery: {}".format(exc), flush=True)
                for _ in range(HZ):
                    self.command(np.zeros((8, 3)))
                    self.step()


def move_group(fleet, motion, goals, limit=45.):
    start = fleet.time()
    settled = None
    while fleet.time() - start <= limit:
        p = fleet.positions()
        u = motion.velocity(p, goals)
        if np.max(norm(p - goals)) < .055 and np.max(norm(u)) < .08:
            if settled is None:
                settled = fleet.time()
            if fleet.time() - settled >= .5:
                return
        else:
            settled = None
        fleet.command(u)
        fleet.step()
    raise RuntimeError("Timed out reaching staging or return positions")


def run(fleet, seed, ids, log):
    pads = check_pads(fleet.positions())
    motion, mission = Motion(), Mission(seed, ids)
    started, result = fleet.time(), 'interrupted'
    try:
        fleet.takeoff()
        move_group(fleet, motion, HOMES)
        old = fleet.positions()
        start = previous = fleet.time()
        while fleet.time() - start <= 240.:
            now = fleet.time()
            p = fleet.positions()
            mission.advance(now-start, now-previous, old, p)
            if mission.finished():
                break
            fleet.command(motion.velocity(p, mission.targets()))
            old, previous = p, now
            fleet.step()
        result = 'returning'
        move_group(fleet, motion, HOMES)
        move_group(fleet, motion, pads)
        fleet.land()
        landed = fleet.positions()
        if np.any(landed[:, 2] > .12) or np.max(norm(landed[:, :2] - pads[:, :2])) > .12:
            raise RuntimeError("Landing was not confirmed at all eight pads")
        result = 'completed' if mission.finished() else 'mission_timeout'
    except SwarmShutdown:
        result = 'swarm_shutdown'
        raise
    except (Exception, KeyboardInterrupt) as exc:
        result = 'operator_stop' if isinstance(exc, OperatorStop) else 'interrupted'
        if isinstance(fleet, CrazyflieFleet):
            fleet.recover(pads, motion)
        if not isinstance(exc, OperatorStop):
            raise
    finally:
        summary = dict(seed=seed, result=result, elapsed_s=round(fleet.time()-started, 2),
                       minimum_pair_m=motion.min_pair if np.isfinite(motion.min_pair) else None,
                       minimum_clearance_m=motion.min_clearance if np.isfinite(
                           motion.min_clearance) else None,
                       repaired=len(mission.completed), events=mission.events, pois={}, drones={})
        for j, name in enumerate(NAMES):
            summary['pois'][name] = dict(decision=mission.decision[j], mean=mission.mean[j],
                                         variance=1. / mission.info[j], service_s=mission.service[j],
                                         certified=mission.decision[j] in ('clear', 'repair'),
                                         repaired=j in mission.completed)
        for i, (cf_id, role) in enumerate(zip(ids, ROLES)):
            by_poi = {NAMES[j]: round(s, 3) for j, s in enumerate(mission.dwell[i]) if s > 0.}
            summary['drones'][cf_id] = dict(role=role, dwell_s=by_poi)
        if log:
            log.write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
        print('{} | {:.2f} s | {} decisions | {} repairs | closest pair {:.3f} m'.format(
            result, summary['elapsed_s'], len(FIXTURES)-mission.decision.count('sense'),
            len(mission.completed), motion.min_pair))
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
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--log', type=Path,
                        help='write decisions, service and per-ID workload as JSON')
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
    if args.log and not args.log.parent.is_dir():
        parser.error('the log directory must exist')
    if args.offline:
        fleet = OfflineFleet()
    else:
        options = ['--sim', '--vis', args.vis, '--dt', str(1. / HZ)] if args.sim else []
        if args.video:
            options += ['--video', args.video]
        fleet = CrazyflieFleet(args.ids, args.sim, options)
    if not run(fleet, args.seed, args.ids, args.log):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
