"""Sphere vs solid AABBs, with exact minima on piecewise-linear odometry segments.

Clearance = distance(center, solid obstacle) - body radius. Inside a solid,
this is -radius (not penetration depth). Ground is a z<=ground_z half-space.
Touching counts as contact. No physical collision response is simulated.
"""
import hashlib
import json
import math
from pathlib import Path

GEOMETRY_FIELDS = ['building_center_distance_m', 'building_clearance_m',
                   'ground_clearance_m', 'obstacle_clearance_m',
                   'segment_building_clearance_m', 'segment_obstacle_clearance_m',
                   'collision_sample', 'collision_segment', 'collision_latched',
                   'odom_gap_s', 'outside_domain', 'route_violation']


def load_scene(path):
    scene = json.loads(Path(path).read_text(encoding='utf-8'))
    if scene['frame'] != 'world' or not scene['buildings']:
        raise ValueError('Expected nonempty fixed world-frame scene')
    for box in scene['buildings'] + [scene['evaluation_domain']]:
        if len(box['min']) != 3 or len(box['max']) != 3 or not all(
                math.isfinite(a) and math.isfinite(b) and a < b
                for a, b in zip(box['min'], box['max'])):
            raise ValueError('Invalid box')
    route = scene['route']
    parts = route.get('segments',[route])
    end = route['x_range'][0]
    for part in parts:
        x,y = part['x_range'],part['y_range']
        if not all(math.isfinite(v) for v in x+y) or x[0]!=end or x[1]<=x[0] or y[1]<=y[0]:
            raise ValueError('Invalid or discontinuous corridor sections')
        end=x[1]
    if end!=route['x_range'][1]:raise ValueError('Incomplete corridor sections')
    return scene


def scene_hash(scene):
    return hashlib.sha256(json.dumps(scene, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def box_distance(p, box):
    return math.sqrt(sum(max(lo-x, 0., x-hi)**2
                         for x, lo, hi in zip(p, box['min'], box['max'])))


def segment_box(a, b, box, radius):
    """Return minimum center distance and earliest sphere contact fraction, or None.

Split at each AABB face crossing; squared distance on each interval is a
quadratic. This uses Euclidean corner distance, not inflated-AABB collision.
"""
    delta = [y-x for x, y in zip(a, b)]
    cuts = [0., 1.]
    for i in range(3):
        if delta[i]:
            cuts.extend(t for t in ((box['min'][i]-a[i])/delta[i],
                                   (box['max'][i]-a[i])/delta[i]) if 0 < t < 1)
    cuts = sorted(set(cuts))
    best = float('inf')
    hit = None
    for lo, hi in zip(cuts, cuts[1:]):
        mid = (lo+hi)/2
        aa = bb = cc = 0.
        for i in range(3):
            x = a[i] + delta[i]*mid
            edge = box['min'][i] if x < box['min'][i] else box['max'][i] if x > box['max'][i] else None
            if edge is not None:
                u, v = a[i]-edge, delta[i]
                aa += v*v
                bb += 2*u*v
                cc += u*u
        def q(t):
            return max(0., aa*t*t+bb*t+cc)
        tmin = min(hi, max(lo, -bb/(2*aa))) if aa else lo
        best = min(best, q(lo), q(hi), q(tmin))
        if hit is None:
            if q(lo) <= radius*radius + 1e-12:
                hit = lo
            elif aa and q(tmin) <= radius*radius + 1e-12:
                disc = max(0., bb*bb-4*aa*(cc-radius*radius))
                root = (-bb-math.sqrt(disc))/(2*aa)
                if lo-1e-10 <= root <= hi+1e-10:
                    hit = min(hi, max(lo, root))
    return math.sqrt(best), hit


def fixed_route_segment(a, b, scene, radius):
    route = scene['route']
    xl, xh = route['x_range']
    dx = b[0]-a[0]
    if dx:
        ends = sorted(((xl-a[0])/dx, (xh-a[0])/dx))
        lo, hi = max(0., ends[0]), min(1., ends[1])
        if lo > hi:
            return False
    elif xl <= a[0] <= xh:
        lo, hi = 0., 1.
    else:
        return False
    yl, yh = route['y_range']
    zl, zh = route['body_z_range']
    for t in (lo, hi):
        p = [x+t*(y-x) for x, y in zip(a, b)]
        if not (yl+radius <= p[1] <= yh-radius and zl+radius <= p[2] <= zh-radius):
            return True
    return False


def route_segment(a, b, scene, radius):
    # Clip each observed segment at EVERY width boundary, including a single
    # odometry interval crossing several zones. Sphere surface must stay inside.
    route = scene['route']
    return any(fixed_route_segment(a,b,{'route':dict(part,body_z_range=route['body_z_range'])},radius)
               for part in route.get('segments',[route]))


class GeometryTracker:
    def __init__(self, scene, radius):
        if not math.isfinite(radius) or not 0 < radius <= 1.5:
            raise ValueError('Body radius must be positive and <=1.5 m')
        self.scene, self.radius = scene, radius
        self.previous = None
        self.first_contact = None
        self.min_building = self.min_all = float('inf')
        self.max_gap = 0.
        self.outside = self.route_violation = False
        self.gates = set()
        self.samples = 0

    def add(self, stamp, pos):
        if len(pos) != 3 or not all(math.isfinite(v) for v in [stamp] + list(pos)):
            raise ValueError('Non-finite geometry sample')
        if self.previous is not None and stamp <= self.previous[0]:
            raise ValueError('Non-increasing geometry timestamp')
        if self.previous is None:
            self.t0 = stamp
        old_t, old_p = self.previous if self.previous else (stamp, pos)
        dt = stamp-old_t
        s, r = self.scene, self.radius
        center = min(box_distance(pos, box) for box in s['buildings'])
        ground = pos[2]-s['ground_z_m']-r
        segment_building = float('inf')
        contacts = []
        for box in s['buildings']:
            distance, t = segment_box(old_p, pos, box, r)
            segment_building = min(segment_building, distance-r)
            if t is not None:
                contacts.append((t, box['id']))
        old_ground = old_p[2]-s['ground_z_m']-r
        segment_ground = min(old_ground, ground)
        if segment_ground <= 0:
            t = 0. if old_ground <= 0 else old_ground/(old_ground-ground)
            contacts.append((t, 'ground'))
        if contacts and self.first_contact is None:
            fraction, obstacle = min(contacts)
            self.first_contact = dict(elapsed_s=old_t-self.t0+fraction*dt, obstacle=obstacle,
                                      segment_start_elapsed_s=old_t-self.t0,
                                      segment_end_elapsed_s=stamp-self.t0)
        domain = s['evaluation_domain']
        outside = not all(lo+r <= x <= hi-r for x, lo, hi in zip(pos, domain['min'], domain['max']))
        violation = route_segment(old_p, pos, s, r)
        self.outside |= outside
        self.route_violation |= violation
        for gate in s['route']['gates_x']:
            if old_p[0] < gate <= pos[0]:
                u = (gate-old_p[0])/(pos[0]-old_p[0])
                p = [a+u*(b-a) for a, b in zip(old_p, pos)]
                if not route_segment(p, p, s, r):
                    self.gates.add(gate)
        segment_all = min(segment_building, segment_ground)
        self.min_building = min(self.min_building, segment_building)
        self.min_all = min(self.min_all, segment_all)
        self.max_gap = max(self.max_gap, dt)
        self.samples += 1
        self.previous = stamp, tuple(pos)
        return dict(building_center_distance_m=center, building_clearance_m=center-r,
                    ground_clearance_m=ground, obstacle_clearance_m=min(center-r, ground),
                    segment_building_clearance_m=segment_building,
                    segment_obstacle_clearance_m=segment_all,
                    collision_sample=int(min(center-r, ground) <= 1e-10),
                    collision_segment=int(bool(contacts)), collision_latched=int(self.first_contact is not None),
                    odom_gap_s=dt, outside_domain=int(outside), route_violation=int(violation))

    def summary(self):
        valid = self.samples > 1 and not self.outside and self.max_gap <= self.scene['max_valid_odom_gap_s']
        return dict(collision_detected=self.first_contact is not None,
                    collision_status='geometric_contact_detected' if self.first_contact else
                    'no_contact_on_evaluated_piecewise_linear_path' if valid else 'inconclusive',
                    first_contact=self.first_contact,
                    minimum_building_clearance_m=self.min_building if self.samples else None,
                    minimum_obstacle_clearance_m=self.min_all if self.samples else None,
                    max_geometry_odom_gap_s=self.max_gap, geometry_coverage_valid=valid,
                    outside_evaluation_domain=self.outside,
                    route_corridor_respected=not self.route_violation,
                    route_gates_crossed=sorted(self.gates),
                    route_completed=not self.route_violation and self.gates == set(self.scene['route']['gates_x']),
                    body_radius_m=self.radius,
                    collision_model='Assumed sphere vs solid AABBs and ground; straight segments between odometry samples; no impact physics')
