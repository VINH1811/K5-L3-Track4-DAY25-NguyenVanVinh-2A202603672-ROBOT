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
    q1, q2 = float(q[0]), float(q[1])
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2), l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = float(x) ** 2 + float(y) ** 2
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)  # luật cos cho góc khuỷu
    if c2 > 1.0 + 1e-9 or c2 < -1.0 - 1e-9:
        return None  # ngoài vành khuyên |l1 − l2| ≤ r ≤ l1 + l2
    c2 = min(1.0, max(-1.0, c2))
    s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
    q2 = math.atan2(-s2 if elbow_up else s2, c2)  # elbow_up: q2 ≤ 0
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    if radius <= 0:
        return occ.copy()
    k = int(math.floor(radius / res + 1e-9))
    out = occ.copy()
    nx, ny = occ.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di * di + dj * dj) * res * res > radius * radius + 1e-12 or (di == 0 and dj == 0):
                continue
            # dịch lưới đi (di, dj): ô (i+di, j+dj) bị chiếm nếu ô (i, j) bị chiếm
            src = occ[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    r = np.asarray(ranges, float).reshape(-1)
    a = np.asarray(angles, float).reshape(-1)
    keep = r < max_range
    if keep.any():
        heading = float(pose[2]) + a[keep]
        ex = float(pose[0]) + r[keep] * np.cos(heading)
        ey = float(pose[1]) + r[keep] * np.sin(heading)
        i = np.floor((ex - spec.x0) / spec.res).astype(int)
        j = np.floor((ey - spec.y0) / spec.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < spec.nx) & (j < spec.ny)
        hits[i[ok], j[ok]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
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
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    inside = lambda c: 0 <= c[0] < nx and 0 <= c[1] < ny  # noqa: E731
    if not inside(start) or not inside(goal) or occ[start] or occ[goal]:
        return None, 0
    SQ2 = math.sqrt(2.0)

    def h(c):  # khoảng cách octile: chấp nhận được với chi phí 1 / √2
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (SQ2 - 1.0) * min(dx, dy)

    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]
    g = {start: 0.0}
    parent = {start: None}
    closed = set()
    heap = [(h(start), 0.0, start)]
    n_expanded = 0
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if cur in closed:
            continue  # bản ghi cũ trong hàng đợi
        closed.add(cur)
        n_expanded += 1
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1], n_expanded
        i, j = cur
        for di, dj, cost in moves:
            nb = (i + di, j + dj)
            if not inside(nb) or occ[nb] or nb in closed:
                continue
            if di and dj and (occ[i + di, j] or occ[i, j + dj]):
                continue  # không cắt góc qua ô bị chặn
            ng = gc + cost
            if ng < g.get(nb, math.inf) - 1e-12:
                g[nb] = ng
                parent[nb] = cur
                heapq.heappush(heap, (ng + h(nb), ng, nb))
    return None, n_expanded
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
    start = np.asarray(start, float)[:2]
    goal = np.asarray(goal, float)[:2]
    lo = np.array([bounds[0], bounds[1]], float)
    hi = np.array([bounds[2], bounds[3]], float)
    cap = int(n_iter) + 1
    nodes = np.zeros((cap, 2))
    cost = np.zeros(cap)
    parent = np.full(cap, -1, int)
    children = [[] for _ in range(cap)]
    nodes[0] = start
    n = 1
    goal_nodes = []  # nút có đoạn thẳng trống tới đích
    first_iter = None

    def update_subtree(k, delta):  # cập nhật chi phí con cháu sau khi nối lại
        stack = list(children[k])
        while stack:
            c = stack.pop()
            cost[c] += delta
            stack.extend(children[c])

    for it in range(int(n_iter)):
        sample = goal.copy() if rng.random() < goal_bias else rng.uniform(lo, hi)
        d2 = np.sum((nodes[:n] - sample) ** 2, axis=1)
        near = int(np.argmin(d2))
        dist = math.sqrt(float(d2[near]))
        if dist < 1e-12:
            continue
        new = sample if dist <= step else nodes[near] + (sample - nodes[near]) * (step / dist)
        if not is_free(nodes[near], new):
            continue
        # Chọn cha: nút trong bán kính cho chi phí tới nhỏ nhất qua một đoạn trống.
        dn = np.sqrt(np.sum((nodes[:n] - new) ** 2, axis=1))
        nbrs = np.flatnonzero(dn <= radius)
        if near not in nbrs:
            nbrs = np.append(nbrs, near)
        best, best_cost = near, cost[near] + dn[near]
        for k in nbrs[np.argsort(cost[nbrs] + dn[nbrs], kind="stable")]:
            c = cost[k] + dn[k]
            if c >= best_cost - 1e-12 and k != near:
                break
            if k == near or is_free(nodes[k], new):
                if c < best_cost or k == near:
                    best, best_cost = int(k), float(c)
                break
        idx = n
        nodes[idx], cost[idx], parent[idx] = new, best_cost, best
        children[best].append(idx)
        n += 1
        # Nối lại: hàng xóm đi qua nút mới nếu rẻ hơn.
        for k in nbrs:
            k = int(k)
            if k == best:
                continue
            c = best_cost + dn[k]
            if c < cost[k] - 1e-12 and is_free(new, nodes[k]):
                children[parent[k]].remove(k)
                parent[k] = idx
                children[idx].append(k)
                delta = c - cost[k]
                cost[k] = c
                update_subtree(k, delta)
        dg = float(np.linalg.norm(goal - new))
        if dg <= goal_tol and (dg < 1e-12 or is_free(new, goal)):
            goal_nodes.append(idx)
            if first_iter is None:
                first_iter = it
    info = {"n_nodes": int(n), "cost": math.inf, "first_iter": first_iter}
    if not goal_nodes:
        return None, info
    # Chạy tiếp sau lần chạm đích đầu tiên; cuối cùng lấy nút đích có tổng chi phí nhỏ nhất.
    end = min(goal_nodes, key=lambda k: cost[k] + float(np.linalg.norm(goal - nodes[k])))
    chain = []
    k = end
    while k != -1:
        chain.append(nodes[k].copy())
        k = parent[k]
    pts = chain[::-1]
    if np.linalg.norm(pts[-1] - goal) > 1e-12:
        pts.append(goal.copy())
    else:
        pts[-1] = goal.copy()
    path = np.array(pts)
    info["cost"] = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [np.asarray(p, float) for p in np.asarray(path, float)]
    for _ in range(int(n_iter)):
        if len(pts) <= 2:
            break
        i, j = sorted(int(v) for v in rng.choice(len(pts), 2, replace=False))
        if j - i <= 1:
            continue
        if is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]  # bỏ các điểm giữa: bất đẳng thức tam giác nên không dài hơn
    return np.array(pts)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b - a, c - b, a - c
    cross = ab[:, 0] * (c - a)[:, 1] - ab[:, 1] * (c - a)[:, 0]  # = 2 · diện tích có dấu
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    k = np.zeros(len(a))
    ok = den > 1e-15
    k[ok] = 2.0 * cross[ok] / den[ok]  # 4·diện tích / (|ab||bc||ca|), dương khi rẽ trái
    return k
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
    P = np.asarray(path, float)
    n = len(P)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    idx = int(min(max(int(idx), 0), n - 1))
    # 1) Điểm gần nhất, chỉ tiến, tìm trong cửa sổ tối đa 2·l_d mét đường phía trước.
    seg = np.linalg.norm(np.diff(P[idx:], axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(seg)]
    end = idx + int(np.searchsorted(arc, 2.0 * lookahead, side="right"))
    window = P[idx:max(end, idx + 1)]
    idx = idx + int(np.argmin(np.hypot(window[:, 0] - x, window[:, 1] - y)))
    # 2) Điểm đích: điểm đầu tiên từ idx cách robot ít nhất l_d, nếu không có thì điểm cuối.
    d = np.hypot(P[idx:, 0] - x, P[idx:, 1] - y)
    far = np.flatnonzero(d >= lookahead)
    t = idx + int(far[0]) if len(far) else n - 1
    target = P[t].copy()
    # 3) Góc tới điểm đích trong hệ robot.
    L = math.hypot(target[0] - x, target[1] - y)
    alpha = float(wrap(math.atan2(target[1] - y, target[0] - x) - yaw))
    if abs(alpha) > math.pi / 2:
        return 0.0, float(w_max * (1.0 if alpha >= 0 else -1.0)), idx, target  # quay tại chỗ
    v = float(v_ref)
    w = 2.0 * v * math.sin(alpha) / L if L > 1e-9 else 0.0
    if abs(w) > w_max:
        v *= w_max / abs(w)  # giữ bán kính quay v/w
        w = math.copysign(w_max, w)
    return v, float(w), idx, target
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
    P = resample(path, 0.05)
    goal = P[-1]
    s0 = world.start if start_pose is None else start_pose
    state = np.array([float(s0[0]), float(s0[1]), float(s0[2]), 0.0, 0.0])
    traj = [state.copy()]
    idx = 0
    status = "timeout"
    n_steps = int(round(max_time / DT))
    if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
        status, n_steps = "goal", 0
    for _ in range(n_steps):
        dist = float(np.linalg.norm(state[:2] - goal))
        v_cmd = v_ref if dist >= lookahead else max(v_ref * dist / lookahead, 0.1)  # giảm tốc gần đích
        v, w, idx, _ = pure_pursuit(state[:3], P, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
            break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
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
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    rng = np.random.default_rng(seed)
    goal = np.asarray(world.goal, float)
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0])
    traj = [state.copy()]
    hits = np.zeros(spec.shape, bool)
    ii, jj = np.meshgrid(np.arange(spec.nx), np.arange(spec.ny), indexing="ij")

    def clear_disc(occ, xy):  # mở một đĩa bán kính inflate quanh xy trong lưới đã làm phồng
        cx, cy = spec.to_xy(spec.to_cell(xy))
        xs = x0 + (ii + 0.5) * res
        ys = y0 + (jj + 0.5) * res
        occ[(xs - cx) ** 2 + (ys - cy) ** 2 <= inflate * inflate] = False

    def replan():
        nonlocal hits
        ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
        hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
        occ = occ.copy()
        for xy in (state[:2], goal):
            c = spec.to_cell(xy)
            if spec.inside(c) and occ[c]:
                clear_disc(occ, xy)
        cells, _ = astar(occ, spec.to_cell(state[:2]), spec.to_cell(goal))
        if cells is None:
            return None
        pts = spec.to_xy(np.array(cells))
        pts[0], pts[-1] = state[:2], goal
        pts = shortcut(pts, lambda a, b: grid_segment_free(spec, occ, a, b), rng, n_iter=100)
        return resample(pts, 0.05)

    status, n_replans = "timeout", 0
    P = replan()
    n_replans += 1
    if P is None:
        status = "no_path"
    else:
        idx, next_plan = 0, replan_every
        for k in range(int(round(max_time / DT))):
            t = k * DT
            if t >= next_plan - 1e-9:
                newP = replan()
                n_replans += 1
                next_plan += replan_every
                if newP is not None:
                    P, idx = newP, 0
            dist = float(np.linalg.norm(state[:2] - goal))
            v_cmd = v_ref if dist >= lookahead else max(v_ref * dist / lookahead, 0.1)
            v, w, idx, _ = pure_pursuit(state[:3], P, idx, lookahead, v_cmd)
            state = unicycle_step(state, v, w)
            traj.append(state.copy())
            if world.collides(state[:2]):
                status = "collision"
                break
            if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
                status = "goal"
                break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj, "n_replans": int(n_replans),
            "map_hits": int(hits.sum())}
    # END BONUS
