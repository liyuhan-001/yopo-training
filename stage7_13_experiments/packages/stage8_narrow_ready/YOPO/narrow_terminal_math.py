"""Fixed-scene simulation terminal reference, with conservative curve clearance checks.

This is an engineering baseline using the known map, not a learned/general obstacle
avoidance policy. Reference limits are not guarantees on actual vehicle tracking.
"""
import math
import numpy as np
from narrow_geometry import segment_box, scene_hash

SETTINGS = dict(version='terminal_v1', scene_sha256='282a21a2b9b94337153a40e235e48d2b32f73c5b9afff560091c42f40af2f231',
                trigger_distance_m=5.0, start_x_min_m=25.7, body_radius_m=.35,
                extra_clearance_m=.30, max_speed_mps=2.1, max_accel_mps2=2.0/3.0,
                max_jerk_mps3=2.0, curve_step_s=.05,
                durations_s=[3.5,4.,4.5,5.,5.5,6.,6.5,7.,7.5,8.])

def derivative(c,order=1):
    for _ in range(order):
        c=np.array([k*c[k] for k in range(1,len(c))])
    return c

def evaluate(c,t):
    return np.polynomial.polynomial.polyval(t,c)

def real_times(poly,duration):
    roots=np.polynomial.polynomial.polyroots(poly)
    return [float(r.real) for r in roots if abs(r.imag)<1e-7 and 0<r.real<duration]

def norm_max(c,duration):
    squared=sum((np.convolve(c[:,j],c[:,j]) for j in range(3)),np.zeros(2*len(c)-1))
    times=[0.,duration]+real_times(np.polynomial.polynomial.polyder(squared),duration)
    return max(float(np.linalg.norm(evaluate(c,t))) for t in times)

class TerminalPlan:
    def __init__(self,p,v,a,goal,duration):
        self.duration=float(duration)
        self.c=np.zeros((6,3));self.c[:3]=[p,v,np.asarray(a)/2]
        T=self.duration
        matrix=np.array([[T**3,T**4,T**5],[3*T*T,4*T**3,5*T**4],[6*T,12*T*T,20*T**3]])
        rhs=np.array([np.asarray(goal)-evaluate(self.c,T),-evaluate(derivative(self.c),T),-evaluate(derivative(self.c,2),T)])
        self.c[3:]=np.linalg.solve(matrix,rhs)
        self.goal=np.asarray(goal,dtype=float)
        self.bounds={name:norm_max(derivative(self.c,k),T) for name,k in [('speed',1),('acceleration',2),('jerk',3)]}

    def sample(self,t):
        if t>=self.duration:return self.goal.copy(),np.zeros(3),np.zeros(3)
        t=max(0.,t)
        return tuple(evaluate(derivative(self.c,k) if k else self.c,t) for k in range(3))

    def clear(self,scene):
        # Bounded acceleration gives a <= a_max*h^2/8 deviation from each chord.
        # Inflate the body by that bound AND a 0.30 m tracking allowance.
        n=max(1,int(math.ceil(self.duration/SETTINGS['curve_step_s'])))
        ts=np.linspace(0,self.duration,n+1);pts=evaluate(self.c,ts).T
        r=SETTINGS['body_radius_m']+SETTINGS['extra_clearance_m']+self.bounds['acceleration']*(self.duration/n)**2/8
        domain=scene['evaluation_domain']
        if np.any(pts<np.asarray(domain['min'])+r) or np.any(pts>np.asarray(domain['max'])-r):return False
        if np.min(pts[:,2])<=scene['ground_z_m']+r:return False
        for a,b in zip(pts,pts[1:]):
            for box in scene['buildings']:
                if segment_box(a,b,box,r)[0]<=r:return False
        return True

def eligible(p,v,goal):
    return (p[0]>=SETTINGS['start_x_min_m'] and np.linalg.norm(np.asarray(p)-goal)<=SETTINGS['trigger_distance_m']
            and np.linalg.norm(v)<=SETTINGS['max_speed_mps'] and v[0]>0)

def make_plan(p,v,a,goal,scene):
    if scene_hash(scene)!=SETTINGS['scene_sha256']:raise ValueError('Terminal baseline is only checked for fixed S7_A scene')
    if not all(math.isfinite(float(x)) for xyz in (p,v,a,goal) for x in xyz):raise ValueError('Non-finite terminal state')
    if list(goal)!=scene['goal'] or not eligible(p,v,goal):return None
    for duration in SETTINGS['durations_s']:
        plan=TerminalPlan(p,v,a,goal,duration)
        if (plan.bounds['speed']<=SETTINGS['max_speed_mps']+1e-8 and
            plan.bounds['acceleration']<=SETTINGS['max_accel_mps2']+1e-8 and
            plan.bounds['jerk']<=SETTINGS['max_jerk_mps3']+1e-8 and plan.clear(scene)):
            return plan
    return None
