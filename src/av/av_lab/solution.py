"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = np.asarray(state, float)
    lr = wheelbase / 2.0
    beta = math.atan((lr / wheelbase) * math.tan(float(steer)))
    return np.array([x + v * math.cos(yaw + beta) * dt, y + v * math.sin(yaw + beta) * dt,
                     yaw + v / lr * math.sin(beta) * dt, max(0.0, v + float(accel) * dt)])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    steer = float(steer)
    return math.inf if abs(steer) < 1e-15 else float(wheelbase / math.tan(steer))
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, bool); h, w = g.shape
    s, t = tuple(map(int, start)), tuple(map(int, goal))
    if not (0 <= s[0] < h and 0 <= s[1] < w and 0 <= t[0] < h and 0 <= t[1] < w) or g[s] or g[t]: return None
    heuristic = lambda p: math.hypot(p[0]-t[0], p[1]-t[1])
    q=[(heuristic(s),0.0,s)]; dist={s:0.0}; prev={}
    while q:
        _,cost,p=heapq.heappop(q)
        if cost != dist.get(p): continue
        if p==t:
            out=[p]
            while out[-1]!=s: out.append(prev[out[-1]])
            return out[::-1]
        for dr in (-1,0,1):
            for dc in (-1,0,1):
                if not (dr or dc): continue
                n=(p[0]+dr,p[1]+dc)
                if not (0<=n[0]<h and 0<=n[1]<w) or g[n]: continue
                if dr and dc and (g[p[0]+dr,p[1]] or g[p[0],p[1]+dc]): continue
                nd=cost+math.hypot(dr,dc)
                if nd+1e-12<dist.get(n,math.inf):
                    dist[n]=nd; prev[n]=p; heapq.heappush(q,(nd+heuristic(n),nd,n))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    start, goal = np.asarray(env.start, float), np.asarray(env.goal, float)
    sr, sc = env.cell_of(start[0], start[1]); gr, gc = env.cell_of(goal[0], goal[1])
    def segment_free(a,b):
        delta=b-a; heading=math.atan2(delta[1],delta[0]); n=max(1,int(math.ceil(np.linalg.norm(delta)/0.25)))
        for u in np.linspace(0,1,n+1):
            x,y=a+delta*u
            for off in (0.0,margin,-margin):
                if not env.pose_free(float(x-math.sin(heading)*off),float(y+math.cos(heading)*off),heading): return False
        return True
    for extra in (margin_cells+1,margin_cells,max(0,margin_cells-1),0):
        g=inflate(env.grid,extra).copy(); g[sr,sc]=False; g[gr,gc]=False
        cells=astar(g,(sr,sc),(gr,gc))
        if cells is None: continue
        pts=np.array([[(c+0.5)*env.cell,(r+0.5)*env.cell] for r,c in cells],float)
        pts[0]=start[:2]; pts[-1]=goal[:2]
        simp=[pts[0]]; i=0
        while i<len(pts)-1:
            j=len(pts)-1
            while j>i+1 and not segment_free(pts[i],pts[j]): j-=1
            simp.append(pts[j]); i=j
        path=fillet(np.asarray(simp),radius,lambda x,y,h: env.pose_free(float(x),float(y),float(h)),step=0.2)
        path=resample(path,spacing); path[0]=start[:2]; path[-1]=goal[:2]
        if env.check_path(path)["valid"]: return path
    return None
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    T=float(T)
    if T<=0: raise ValueError("T must be positive")
    c0=float(d0); c1=float(d_dot0); c2=0.0
    M=np.array([[T**3,T**4,T**5],[3*T**2,4*T**3,5*T**4],[6*T,12*T**2,20*T**3]],float)
    c3,c4,c5=np.linalg.solve(M,np.array([d1-c0-c1*T,-c1,0.0]))
    coeff=np.array([c0,c1,c2,c3,c4,c5]); t=np.arange(0.0,T,dt)
    if len(t)==0 or t[-1]<T-1e-10: t=np.r_[t,T]
    else: t[-1]=T
    d=sum(coeff[i]*t**i for i in range(6)); s=s0+v*t; x,y,_=road.to_xy(s,d)
    jerk=6*c3+24*c4*t+60*c5*t**2
    return {"t":t,"s":s,"d":d,"xy":np.stack([x,y],axis=1),"jerk_cost":float(np.sum(jerk**2)*dt),"coeffs":coeff}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D=abs(float(D))
    if D==0: return 0.0
    return max(math.sqrt((10/math.sqrt(3))*D/a_lat_max), (60*D/j_lat_max)**(1/3))
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integ,prev=state; integ=float(np.clip(float(integ)+float(err)*dt,-i_limit,i_limit))
    deriv=0.0 if prev is None or dt<=0 else (err-prev)/dt
    return float(np.clip(kp*err+ki*integ+kd*deriv,-limit,limit)),(integ,float(err))
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x,y,yaw=map(float,pose); tx,ty=map(float,target); dx,dy=tx-x,ty-y
    lx=math.cos(yaw)*dx+math.sin(yaw)*dy; ly=-math.sin(yaw)*dx+math.cos(yaw)*dy; l2=lx*lx+ly*ly
    return 0.0 if l2<1e-6 else math.atan2(2*wheelbase*ly,l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    xy=np.asarray(path_xy,float); pyaw=np.asarray(path_yaw,float); x,y,yaw=map(float,pose)
    fx=x+wheelbase/2*math.cos(yaw); fy=y+wheelbase/2*math.sin(yaw)
    i=int(np.argmin((xy[:,0]-fx)**2+(xy[:,1]-fy)**2)); p=xy[i]
    e=math.cos(pyaw[i])*(fy-p[1])-math.sin(pyaw[i])*(fx-p[0])
    return _wrap(pyaw[i]-yaw)+math.atan2(-k*e,max(0.0,v)+k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        s,d,_=map(float,self.road.project(obs["ego"][0],obs["ego"][1],float(obs["frenet"][0])))
        if self.lane_d is None: self.lane_d=float(self.road.lane_d(int(self.road.lane_index(d))))
        v=float(obs["ego"][3]); target_v=curve_speed(self.road,s,self.v_set)
        if self.law=="pure_pursuit":
            ld=max(self.ld_min,self.ld_gain*max(v,1.0)); x,y,_=self.road.to_xy(s+ld,self.lane_d)
            steer=pure_pursuit(obs["ego"][:3],(x,y))
        else:
            ss=np.clip(s+np.arange(-5,81,1.0),0,self.road.length); x,y,yaw=self.road.to_xy(ss,np.full_like(ss,self.lane_d))
            steer=stanley(obs["ego"][:3],v,np.c_[x,y],yaw,self.k)+ (math.atan(2.8*float(self.road.curvature_at(s))) if self.ff else 0.0)
        accel,self.pid=pid_step(self.pid,target_v-v,0.05,self.kp_v,self.ki_v,limit=3.0,i_limit=10.0)
        return float(np.clip(steer,-MAX_STEER,MAX_STEER)),accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None: return float(lane_d)
        return float(np.interp(float(t),self.plan["t"],self.plan["d"],left=self.plan["d"][0],right=self.plan["d"][-1]))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        acts=self.perceive(obs)
        if self.target is None: self.target=int(self.road.lane_index(d))
        if self.cooldown>0: self.cooldown=max(0.0,self.cooldown-0.05)
        lane=float(self.road.lane_d(self.target)); chosen=self.target
        if self.cooldown<=0:
            if self.target>0 and not self.blocked_ahead(lane,s,v,acts) and self.lane_is_safe(self.target-1,s,d,v,acts): chosen=self.target-1
            elif self.blocked_ahead(lane,s,v,acts):
                opts=[i for i in (self.target+1,self.target-1) if 0<=i<self.road.lanes and self.lane_is_safe(i,s,d,v,acts)]
                if opts: chosen=min(opts,key=lambda i:(abs(i-self.target),i))
        if chosen!=self.target:
            target_d=float(self.road.lane_d(chosen)); T=max(self.t_lc,min_duration(target_d-d))
            self.plan=quintic_lane_change(self.road,s,d,0.0,target_d,max(v,1.0),T,dt=0.05); self.plan_start=float(obs["t"])
            self.target=chosen; self.cooldown=T+1.0
        return acts
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        s,d,psi=map(float,obs["frenet"]); v=float(obs["ego"][3]); acts=self._decide(obs,s,d,v,None)
        lane_d=float(self.road.lane_d(self.target)); elapsed=max(0.0,float(obs["t"])-getattr(self,"plan_start",float(obs["t"])))
        dref=self._d_ref(elapsed,lane_d); ss=np.clip(s+np.arange(-5,81,1.0),0,self.road.length)
        if self.plan is None: dd=np.full_like(ss,lane_d)
        else: dd=np.interp(np.clip(elapsed+np.maximum(0,ss-s)/max(v,1.0),self.plan["t"][0],self.plan["t"][-1]),self.plan["t"],self.plan["d"])
        x,y,pyaw=self.road.to_xy(ss,dd); ego=obs["ego"]
        steer=stanley(ego[:3],v,np.c_[x,y],pyaw,self.k_lat,self.k_soft)+math.atan(2.8*float(self.road.curvature_at(s)))
        steer=float(np.clip(steer,-MAX_STEER,MAX_STEER)); lanes=[lane_d]
        self.accel=self.speed_command(s,d,v,lanes,acts,self.accel,0.05)
        return steer,float(self.accel),{"target_lane":self.target,"d_ref":dref}
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    N=int(horizon); v=np.broadcast_to(np.asarray(v,float),(N,)); kappa=np.broadcast_to(np.asarray(kappa,float),(N,))
    def rollout(u):
        ey=np.empty(N+1); ep=np.empty(N+1); ey[0]=e_y; ep[0]=e_psi
        for i in range(N):
            ey[i+1]=ey[i]+v[i]*dt*ep[i]; ep[i+1]=ep[i]+v[i]*dt/wheelbase*u[i]-v[i]*kappa[i]*dt
        return ey,ep
    def project(u):
        u=np.clip(u,-max_steer,max_steer); prev=float(steer_prev)
        for i in range(N): u[i]=np.clip(u[i],prev-max_rate*dt,prev+max_rate*dt); prev=u[i]
        return np.clip(u,-max_steer,max_steer)
    refv=np.broadcast_to(np.asarray(ref,float),(N,))
    def cost(u):
        ey,ep=rollout(u)
        return float(q_y*np.sum(ey[1:]**2)+q_psi*np.sum(ep[1:]**2)+r*np.sum((u-refv)**2)+r_rate*np.sum(np.diff(np.r_[steer_prev,u])**2))
    u=project(np.asarray(warm,float).copy()) if warm is not None and len(warm)==N else np.full(N,float(steer_prev)); eps=1e-5
    zero=np.zeros(N); f0=cost(zero); H=np.zeros((N,N)); grad0=np.zeros(N)
    basis=[]
    for j in range(N):
        ej=np.zeros(N); ej[j]=eps; basis.append(ej)
        grad0[j]=(cost(ej)-cost(-ej))/(2*eps)
        H[j,j]=(cost(ej)+cost(-ej)-2*f0)/(eps*eps)
    for i in range(N):
        for j in range(i):
            hij=(cost(basis[i]+basis[j])-cost(basis[i])-cost(basis[j])+f0)/(eps*eps)
            H[i,j]=H[j,i]=hij
    step=1.0/max(float(np.linalg.eigvalsh(H).max()),1e-9)
    for _ in range(max(int(iters),120)):
        nxt=project(u-step*(H@u+grad0))
        if np.max(np.abs(nxt-u))<1e-8: u=nxt; break
        u=nxt
    ey,ep=rollout(u); return float(u[0]),{"u":u,"e_y":ey,"e_psi":ep,"cost":cost(u)}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    v=max(0.0,float(v)); delta=float(steer); a=float(accel)
    cap=math.atan(a_lat_max*wheelbase/max(v*v,1e-12)); clipped=float(np.clip(delta,-cap,cap)); lat=abs(clipped-delta)>1e-12
    ttc=math.inf; brake=False
    if gap is not None and v>v_lead:
        ttc=float(gap)/(v-v_lead)
        if ttc<ttc_min:
            need=-(v-v_lead)**2/(2*max(float(gap)-d0,0.5)); a=min(a,need); brake=True
    return clipped,a,{"lat_clamped":lat,"ttc":ttc,"brake":brake}
    # END BONUS
