"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = np.asarray(q, float)
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c2 < -1.0 - 1e-12 or c2 > 1.0 + 1e-12:
        return None
    c2 = float(np.clip(c2, -1.0, 1.0))
    q2 = (-1.0 if elbow_up else 1.0) * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([(q1 + math.pi) % (2 * math.pi) - math.pi,
                     (q2 + math.pi) % (2 * math.pi) - math.pi])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, bool)
    if radius <= 0:
        return g.copy()
    n = int(math.floor(radius / res + 1e-12))
    out = g.copy()
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if (di * res) ** 2 + (dj * res) ** 2 <= radius ** 2 + 1e-12:
                h, w = g.shape
                dst_i, dst_j = max(0, di), max(0, dj)
                src_i, src_j = max(0, -di), max(0, -dj)
                ni, nj = h - abs(di), w - abs(dj)
                out[dst_i:dst_i+ni, dst_j:dst_j+nj] |= g[src_i:src_i+ni, src_j:src_j+nj]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    raw = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, bool).copy()
    ranges, angles = np.asarray(ranges, float), np.asarray(angles, float)
    x, y, yaw = map(float, pose)
    valid = np.isfinite(ranges) & (ranges >= 0) & (ranges < max_range)
    xx = x + ranges[valid] * np.cos(yaw + angles[valid])
    yy = y + ranges[valid] * np.sin(yaw + angles[valid])
    ii = np.floor((xx - spec.x0) / spec.res).astype(int)
    jj = np.floor((yy - spec.y0) / spec.res).astype(int)
    inside = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
    raw[ii[inside], jj[inside]] = True
    return raw, inflate_grid(raw, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    g = np.asarray(occ, bool)
    h, w = g.shape
    s, t = tuple(map(int, start)), tuple(map(int, goal))
    if not (0 <= s[0] < h and 0 <= s[1] < w and 0 <= t[0] < h and 0 <= t[1] < w) or g[s] or g[t]:
        return None, 0
    heur = lambda p: math.hypot(p[0]-t[0], p[1]-t[1])
    q = [(heur(s), 0.0, s)]
    costs, prev = {s: 0.0}, {}
    expanded = 0
    while q:
        _, cost, p = heapq.heappop(q)
        if cost != costs.get(p):
            continue
        expanded += 1
        if p == t:
            path = [p]
            while path[-1] != s:
                path.append(prev[path[-1]])
            return path[::-1], expanded
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if not (di or dj): continue
                n = (p[0]+di, p[1]+dj)
                if not (0 <= n[0] < h and 0 <= n[1] < w) or g[n]: continue
                if di and dj and (g[p[0]+di, p[1]] or g[p[0], p[1]+dj]): continue
                nc = cost + math.hypot(di, dj)
                if nc + 1e-12 < costs.get(n, math.inf):
                    costs[n], prev[n] = nc, p
                    heapq.heappush(q, (nc + heur(n), nc, n))
    return None, expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    nodes = [start.copy()]; parents = [-1]; costs = [0.0]
    first = None
    for it in range(int(n_iter)):
        sample = goal if rng.random() < goal_bias else np.array([rng.uniform(bounds[0], bounds[2]), rng.uniform(bounds[1], bounds[3])])
        arr = np.asarray(nodes)
        near_i = int(np.argmin(np.sum((arr-sample)**2, axis=1)))
        delta = sample - nodes[near_i]; d = float(np.linalg.norm(delta))
        if d < 1e-12: continue
        point = nodes[near_i] + delta * min(1.0, step/d)
        if not is_free(nodes[near_i], point): continue
        distances = np.linalg.norm(arr-point, axis=1)
        near = np.flatnonzero(distances <= radius)
        parent = near_i; best = costs[parent] + float(np.linalg.norm(point-nodes[parent]))
        for j in near:
            c = costs[j] + distances[j]
            if c < best and is_free(nodes[j], point): parent, best = int(j), float(c)
        ni = len(nodes); nodes.append(point); parents.append(parent); costs.append(best)
        for j in near:
            c = best + distances[j]
            if c + 1e-12 < costs[int(j)] and is_free(point, nodes[int(j)]):
                old_parent = parents[int(j)]; parents[int(j)] = ni; costs[int(j)] = c
                stack = [int(j)]
                while stack:
                    u = stack.pop()
                    for v in range(len(nodes)):
                        if parents[v] == u:
                            costs[v] = costs[u] + float(np.linalg.norm(nodes[v]-nodes[u])); stack.append(v)
        if first is None and np.linalg.norm(point-goal) <= goal_tol and is_free(point, goal): first = it
    terminals = [i for i,p in enumerate(nodes) if np.linalg.norm(p-goal) <= goal_tol and is_free(p, goal)]
    if not terminals:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": first}
    end = min(terminals, key=lambda i: costs[i] + float(np.linalg.norm(nodes[i]-goal)))
    path = [goal.copy()]; cur = end
    while cur >= 0:
        path.append(nodes[cur]); cur = parents[cur]
    path = np.asarray(path[::-1])
    cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": len(nodes), "cost": cost, "first_iter": first}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, float)
    if len(p) <= 2: return p.copy()
    out = p.copy()
    for _ in range(n_iter):
        if len(out) <= 2: break
        i, j = sorted(rng.choice(len(out), 2, replace=False).tolist())
        if j <= i+1 or not is_free(out[i], out[j]): continue
        out = np.vstack([out[:i+1], out[j:]])
    return out
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = np.asarray(resample(path, spacing), float)
    if len(p) < 3: return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b-a, c-b, a-c
    cross = ab[:,0]*bc[:,1] - ab[:,1]*bc[:,0]
    area2 = np.abs(cross)
    denom = np.linalg.norm(ab,axis=1)*np.linalg.norm(bc,axis=1)*np.linalg.norm(ca,axis=1)
    return np.divide(2*cross, denom, out=np.zeros_like(cross), where=denom>1e-12)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    p = np.asarray(path, float); x,y,yaw = map(float, pose); idx = int(np.clip(idx, 0, len(p)-1))
    ds = np.linalg.norm(np.diff(p, axis=0), axis=1); cum = np.r_[0.0, np.cumsum(ds)]
    dist = np.linalg.norm(p - [x,y], axis=1)
    hi = int(np.searchsorted(cum, cum[idx] + 2*lookahead, side="right")-1); hi = max(idx, min(hi, len(p)-1))
    idx = max(idx, idx + int(np.argmin(dist[idx:hi+1])))
    target_i = len(p)-1
    for j in range(idx, len(p)):
        if np.linalg.norm(p[j]-[x,y]) >= lookahead:
            target_i=j; break
    target=p[target_i]; dx,dy=target-[x,y]
    alpha=wrap(math.atan2(dy,dx)-yaw); length=max(math.hypot(dx,dy),1e-9)
    if abs(alpha)>math.pi/2: return 0.0, w_max*math.copysign(1.0,alpha), idx, target.copy()
    w=2*v_ref*math.sin(alpha)/length; v=float(v_ref)
    if abs(w)>w_max:
        v*=w_max/abs(w); w=math.copysign(w_max,w)
    return v,w,idx,target.copy()
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = np.asarray(resample(path, 0.05), float)
    pose = np.asarray(world.start if start_pose is None else start_pose, float)
    state = np.r_[pose, 0.0, 0.0]; traj=[state.copy()]; idx=0; elapsed=0.0; status="timeout"
    while elapsed < max_time - 1e-12:
        d=float(np.linalg.norm(state[:2]-p[-1]))
        if d <= goal_tol: status="goal"; break
        vr=v_ref if d>=lookahead else max(0.1, v_ref*d/max(lookahead,1e-9))
        v,w,idx,_=pure_pursuit(state[:3],p,idx,lookahead,vr)
        nxt=unicycle_step(state,v,w); elapsed+=DT
        if world.collides(nxt[:2]): state=nxt; traj.append(state.copy()); status="collision"; break
        state=nxt; traj.append(state.copy())
    if status=="timeout" and np.linalg.norm(state[:2]-p[-1])<=goal_tol: status="goal"
    return {"status":status,"time":round((len(traj)-1)*DT,10),"traj":np.asarray(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    from .world import map_grid
    spec, _ = map_grid(world, res, 0.0)
    raw = np.zeros(spec.shape, bool); rng = np.random.default_rng(seed)
    state = np.r_[np.asarray(world.start, float), 0.0, 0.0]
    traj=[state.copy()]; idx=0; path=None; next_plan=-math.inf; replans=0; map_hits=0
    status="timeout"; elapsed=0.0; goal=np.asarray(world.goal,float)
    while elapsed < max_time-1e-12:
        if np.linalg.norm(state[:2]-goal)<=goal_tol: status="goal"; break
        if elapsed+1e-12>=next_plan or path is None:
            ranges,angles=lidar_scan(world,state[:3],n_beams,noise_std=noise_std,rng=rng)
            raw, inflated=scan_to_grid(ranges,angles,state[:3],spec,max_range=6.0,inflate=inflate,occ=raw)
            map_hits=int(raw.sum()); inflated=np.asarray(inflated,bool).copy()
            for point in (state[:2],goal):
                ci,cj=spec.to_cell(point)
                rr=int(math.ceil(inflate/res))
                for di in range(-rr,rr+1):
                    for dj in range(-rr,rr+1):
                        i,j=ci+di,cj+dj
                        if di*di+dj*dj<=rr*rr and spec.inside((i,j)): inflated[i,j]=False
            start_cell=spec.to_cell(state[:2]); goal_cell=spec.to_cell(goal)
            cells,_=astar(inflated,start_cell,goal_cell)
            replans+=1; next_plan=elapsed+max(replan_every,DT); idx=0
            if cells is None:
                path=None
                if replans>1: status="no_path"; break
            else:
                path=spec.to_xy(np.asarray(cells)); path[0]=state[:2]; path[-1]=goal
                path=resample(path,0.05)
        if path is None:
            elapsed+=DT; state=unicycle_step(state,0.0,0.0); traj.append(state.copy()); continue
        d=float(np.linalg.norm(state[:2]-goal)); vr=v_ref if d>=lookahead else max(0.1,v_ref*d/max(lookahead,1e-9))
        v,w,idx,_=pure_pursuit(state[:3],path,idx,lookahead,vr)
        state=unicycle_step(state,v,w); elapsed+=DT; traj.append(state.copy())
        if world.collides(state[:2]): status="collision"; break
    if status=="timeout" and np.linalg.norm(state[:2]-goal)<=goal_tol: status="goal"
    return {"status":status,"time":round((len(traj)-1)*DT,10),"traj":np.asarray(traj),"n_replans":replans,"map_hits":map_hits}
    # END BONUS
