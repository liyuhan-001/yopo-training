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
    if len(route['body_z_range'])!=2 or not all(math.isfinite(x) for x in route['body_z_range']) or route['body_z_range'][0]>=route['body_z_range'][1]:
        raise ValueError('Invalid route height')
    if not route['rectangles'] or not route['gates']:raise ValueError('Missing route geometry')
    for rect in route['rectangles']:
        if len(rect['min'])!=2 or len(rect['max'])!=2 or not all(math.isfinite(a) and math.isfinite(b) and a<b for a,b in zip(rect['min'],rect['max'])):raise ValueError('Invalid route rectangle')
    names=set()
    for gate in route['gates']:
        lo,hi=gate['other_range']
        if gate['axis'] not in (0,1) or not all(math.isfinite(x) for x in [gate['value'],lo,hi]) or lo>=hi or gate['id'] in names:raise ValueError('Invalid route gate')
        names.add(gate['id'])
    return scene


def scene_hash(scene):
    return hashlib.sha256(json.dumps(scene, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def box_distance(p, box):
    return math.sqrt(sum(max(lo-x, 0., x-hi)**2
                         for x, lo, hi in zip(p, box['min'], box['max'])))


def segment_box(a, b, box, radius):
    """Return minimum center distance and earliest sphere contact fraction, or None.

Split at each AABB face crossing; squared distance on each interval is a
quadratic. This uses Euclidean rightcorner distance, not inflated-AABB collision.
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


def route_segment(a, b, scene, radius):
    """True if any part of the center segment leaves the eroded route union.

    Erode each rectangle first, then take the union. This is conservative
    near the inner rightcorner; obstacle contact is evaluated separately in Euclidean distance.
    Interval coverage catches an excursion even when both endpoints are valid.
    """
    route=scene['route'];zl,zh=route['body_z_range']
    if any(not zl+radius<=p[2]<=zh-radius for p in (a,b)):return True
    intervals=[]
    for rect in route['rectangles']:
        lo,hi=0.,1.
        for axis in (0,1):
            mn,mx=rect['min'][axis]+radius,rect['max'][axis]-radius
            delta=b[axis]-a[axis]
            if mn>mx:lo,hi=1.,0.;break
            if delta:
                t0,t1=sorted(((mn-a[axis])/delta,(mx-a[axis])/delta))
                lo,hi=max(lo,t0),min(hi,t1)
            elif not mn<=a[axis]<=mx:lo,hi=1.,0.;break
        if lo<=hi:intervals.append((lo,hi))
    covered=0.
    for lo,hi in sorted(intervals):
        if lo>covered+1e-12:return True
        covered=max(covered,hi)
        if covered>=1.-1e-12:return False
    return True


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
        crossings=[]
        for gate in s['route']['gates']:
            axis=gate['axis'];value=gate['value']
            if (old_p[axis]<value<=pos[axis] if axis==0 else old_p[axis]>value>=pos[axis]):
                u=(value-old_p[axis])/(pos[axis]-old_p[axis])
                p=[a+u*(b-a) for a,b in zip(old_p,pos)]
                low,high=gate['other_range']
                if low+r<=p[1-axis]<=high-r and not route_segment(p,p,s,r):crossings.append((u,gate['id']))
        order=[g['id'] for g in s['route']['gates']]
        for _,name in sorted(crossings):
            if len(self.gates)<len(order) and name==order[len(self.gates)]:self.gates.add(name)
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
                    route_gates_crossed=[g['id'] for g in self.scene['route']['gates'] if g['id'] in self.gates],
                    route_completed=not self.route_violation and self.gates == {g['id'] for g in self.scene['route']['gates']},
                    body_radius_m=self.radius,
                    collision_model='Assumed sphere vs solid AABBs and ground; straight segments between odometry samples; no impact physics')
