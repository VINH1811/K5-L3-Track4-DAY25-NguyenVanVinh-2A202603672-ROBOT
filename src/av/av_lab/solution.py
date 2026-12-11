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
    x, y, yaw, v = (float(q) for q in np.asarray(state, float)[:4])
    lr = wheelbase / 2.0
    beta = math.atan(lr / wheelbase * math.tan(steer))  # góc trượt tại trọng tâm
    x += v * math.cos(yaw + beta) * dt
    y += v * math.sin(yaw + beta) * dt
    yaw += v / lr * math.sin(beta) * dt
    v = max(0.0, v + accel * dt)
    return np.array([x, y, yaw, v])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    if steer == 0:
        return math.inf
    return wheelbase / math.tan(steer)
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
    g = np.asarray(blocked, bool)
    H, W = g.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    inside = lambda c: 0 <= c[0] < H and 0 <= c[1] < W  # noqa: E731
    if not inside(start) or not inside(goal) or g[start] or g[goal]:
        return None
    h = lambda c: math.hypot(c[0] - goal[0], c[1] - goal[1])  # noqa: E731  heuristic Euclid
    SQ2 = math.sqrt(2.0)
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]
    best = {start: 0.0}
    parent = {start: None}
    closed = set()
    heap = [(h(start), 0.0, start)]
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        r, c = cur
        for dr, dc, cost in moves:
            nb = (r + dr, c + dc)
            if not inside(nb) or g[nb] or nb in closed:
                continue
            if dr and dc and (g[r + dr, c] or g[r, c + dc]):
                continue  # không cắt góc
            ng = gc + cost
            if ng < best.get(nb, math.inf) - 1e-12:
                best[nb] = ng
                parent[nb] = cur
                heapq.heappush(heap, (ng + h(nb), ng, nb))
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
    sx, sy = float(env.start[0]), float(env.start[1])
    gx, gy = float(env.goal[0]), float(env.goal[1])
    s_cell, g_cell = env.cell_of(sx, sy), env.cell_of(gx, gy)
    cells = None
    for m in range(int(margin_cells) + 1, -1, -1):  # làm phồng mỏng dần nếu không có đường
        blocked = inflate(env.grid, m)
        blocked[s_cell] = blocked[g_cell] = False
        cells = astar(blocked, s_cell, g_cell)
        if cells is not None:
            break
    if cells is None:
        return None
    pts = np.array([[(c + 0.5) * env.cell, (r + 0.5) * env.cell] for r, c in cells], float)
    pts[0], pts[-1] = (sx, sy), (gx, gy)

    def free(x, y, heading):
        """Thân xe trống tại (x, y, heading), cả khi dịch ``margin`` m sang hai bên; điểm cũng phải trống
        theo cách ``check_path`` kiểm (đĩa 0,45 m)."""
        nx, ny = -math.sin(heading), math.cos(heading)
        return (env.point_free(x, y, 0.45)
                and all(env.pose_free(x + k * margin * nx, y + k * margin * ny, heading) for k in (0.0, -1.0, 1.0)))

    def segment_free(a, b):
        L = float(np.hypot(*(b - a)))
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        n = max(1, int(math.ceil(L / 0.25)))
        return all(free(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, heading) for k in range(n + 1))

    # Bỏ điểm thừa: từ mỗi điểm nhảy tới điểm xa nhất còn nối thẳng được.
    keep = [0]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not segment_free(pts[i], pts[j]):
            j -= 1
        keep.append(j)
        i = j
    short = pts[keep]
    smooth = fillet(short, radius, free)
    return resample(smooth, spacing)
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
    T = float(T)
    c0, c1, c2 = float(d0), float(d_dot0), 0.0
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    rhs = np.array([float(d1) - (c0 + c1 * T + c2 * T * T), -(c1 + 2 * c2 * T), -2 * c2])
    c3, c4, c5 = np.linalg.solve(A, rhs)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])
    n = max(1, int(round(T / dt)))
    t = np.linspace(0.0, T, n + 1)
    d = np.polyval(coeffs[::-1], t)
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t * t
    return {"t": t, "s": s, "d": d, "xy": np.stack([np.asarray(x, float), np.asarray(y, float)], axis=1),
            "jerk_cost": float(np.sum(jerk ** 2) * (T / n)), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(float(D))
    t_acc = math.sqrt(10.0 / math.sqrt(3.0) * D / a_lat_max)   # đỉnh gia tốc ngang = a_lat_max
    t_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)               # đỉnh jerk ngang = j_lat_max
    return max(t_acc, t_jerk)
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
    integral, prev = state
    integral = max(-i_limit, min(i_limit, float(integral) + err * dt))  # chống bão hoà tích phân
    deriv = 0.0 if prev is None else (err - prev) / dt              # bước đầu không đạo hàm
    u = kp * err + ki * integral + kd * deriv
    u = max(-limit, min(limit, u))
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    dx, dy = float(target[0]) - x, float(target[1]) - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = lx * lx + ly * ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    fx, fy = x + 0.5 * wheelbase * math.cos(yaw), y + 0.5 * wheelbase * math.sin(yaw)  # trục trước
    P = np.asarray(path_xy, float)
    Y = np.asarray(path_yaw, float)
    p = int(np.argmin((P[:, 0] - fx) ** 2 + (P[:, 1] - fy) ** 2))
    nx, ny = -math.sin(Y[p]), math.cos(Y[p])
    e = (fx - P[p, 0]) * nx + (fy - P[p, 1]) * ny  # dương khi trục trước ở BÊN TRÁI đường
    return _wrap(Y[p] - yaw) + math.atan2(-k * e, v + k_soft)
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
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:
            self.lane_d = float(obs["lane"]["d_centers"][obs["lane"]["index"]])
        road, L = self.road, WHEELBASE
        if self.law == "stanley":
            ss = s + np.arange(-2.0, 30.0, 0.5)
            px, py, pyaw = road.to_xy(ss, np.full_like(ss, self.lane_d))
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), np.asarray(pyaw), k=self.k)
            if self.ff:  # feed-forward độ cong tại trục trước
                steer += math.atan(L * float(road.curvature_at(s + 0.5 * L)))
        else:
            ld = max(self.ld_min, self.ld_gain * v)
            rx, ry = x - 0.5 * L * math.cos(yaw), y - 0.5 * L * math.sin(yaw)   # trục sau
            tx, ty, _ = road.to_xy(s - 0.5 * L + ld, self.lane_d)
            steer = pure_pursuit((rx, ry, yaw), (float(tx), float(ty)))
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        v_ref = curve_speed(road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, v_ref - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=20.0)
        return steer, accel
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
        p = self.plan
        if p is not None:
            tau = t - p["t0"]
            if tau < p["T"]:
                return float(np.polyval(p["coeffs"][::-1], max(tau, 0.0)))
        return float(lane_d)
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        road = self.road
        dt = 0.05
        self.cooldown = max(0.0, self.cooldown - dt)
        if self.target is None:
            self.target = int(obs["lane"]["index"])
        t = float(obs["t"])
        if self.plan is not None:
            if t - self.plan["t0"] < self.plan["T"]:
                return  # đang đổi làn: không quyết định lại
            self.plan = None
        cur = self.target
        cur_d = float(road.lane_d(cur))
        new = None
        if self.cooldown <= 0.0 and self.blocked_ahead(cur_d, s, v, acts):
            # Xe chậm chắn trước: chọn làn kề an toàn có khoảng trống phía trước tốt nhất, hoà thì ưu tiên bên phải.
            best = None
            for lane in (cur - 1, cur + 1):
                if not self.lane_is_safe(lane, s, d, v, acts):
                    continue
                lead = self.lead_gap(float(road.lane_d(lane)), s, acts)
                if lead is not None and self.blocked_ahead(float(road.lane_d(lane)), s, v, acts):
                    continue
                score = (math.inf if lead is None else lead[0] + 3.0 * (lead[1] - v), -lane)
                if best is None or score > best[0]:
                    best = (score, lane)
            if best is not None:
                new = best[1]
        elif self.cooldown <= 0.0 and cur > 0:
            # Về làn phải khi làn đó trống phía trước và an toàn.
            right_d = float(road.lane_d(cur - 1))
            lead = self.lead_gap(right_d, s, acts)
            if (lead is None or (lead[0] > 80.0 and lead[1] >= v - 0.5)) and self.lane_is_safe(cur - 1, s, d, v, acts):
                new = cur - 1
        if new is not None and new != cur:
            T = max(self.t_lc, min_duration(float(road.lane_d(new)) - d))
            vd = float(obs["ego"][3]) * math.sin(float(obs["frenet"][2]))   # vận tốc ngang hiện tại
            plan = quintic_lane_change(road, s, d, vd, float(road.lane_d(new)), max(v, 1.0), T)
            plan.update({"t0": t, "T": T, "from": cur, "to": new})
            self.plan, self.target = plan, new
            self.cooldown = T + 3.0
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        road, L = self.road, WHEELBASE
        t = float(obs["t"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)
        lane_d = float(road.lane_d(self.target))
        lanes = [lane_d]
        if self.plan is not None:
            lanes.append(float(road.lane_d(self.plan["from"])))
        self.accel = self.speed_command(s, d, v, lanes, acts, self.accel)
        # Đường tham chiếu: d theo kế hoạch bậc 5 (theo thời gian tới điểm đó), đổi sang x-y trên đường.
        vv = max(v, 1.0)
        ds = np.arange(-2.0, 30.0, 0.5)
        dref = np.array([self._d_ref(t + q / vv, lane_d) for q in ds])
        px, py, ryaw = road.to_xy(s + ds, dref)
        slope = np.gradient(dref, ds)
        pyaw = np.asarray(ryaw, float) + np.arctan(slope)
        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(L * float(road.curvature_at(s + 0.5 * L)))   # feed-forward độ cong
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        return steer, self.accel, {"plan": np.stack([px, py], axis=1)}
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
    N = int(horizon)
    vk = np.broadcast_to(np.asarray(v, float), (N,)).astype(float)
    kap = np.broadcast_to(np.asarray(kappa, float), (N,)).astype(float)
    rk = np.broadcast_to(np.asarray(ref, float), (N,)).astype(float)
    # Sai số dự đoán tuyến tính theo u: x_k = Fx·x0 + Gx·u + wx.
    Ey, Ep = np.zeros((N + 1, N)), np.zeros((N + 1, N))
    ey0, ep0 = np.zeros(N + 1), np.zeros(N + 1)
    ey0[0], ep0[0] = float(e_y), float(e_psi)
    for k in range(N):
        Ey[k + 1] = Ey[k] + vk[k] * dt * Ep[k]
        ey0[k + 1] = ey0[k] + vk[k] * dt * ep0[k]
        Ep[k + 1] = Ep[k]
        Ep[k + 1, k] += vk[k] * dt / wheelbase
        ep0[k + 1] = ep0[k] - vk[k] * kap[k] * dt
    D = np.eye(N) - np.eye(N, k=-1)       # u_k − u_{k−1}
    d0 = np.zeros(N)
    d0[0] = -float(steer_prev)
    Hm = (2 * q_y * Ey[1:].T @ Ey[1:] + 2 * q_psi * Ep[1:].T @ Ep[1:] + 2 * r * np.eye(N) + 2 * r_rate * D.T @ D)
    gv = (2 * q_y * Ey[1:].T @ (ey0[1:] - rk) + 2 * q_psi * Ep[1:].T @ ep0[1:] + 2 * r_rate * D.T @ d0)
    step = 1.0 / float(np.max(np.linalg.eigvalsh(Hm)))

    def project(u):
        out = np.empty_like(u)
        prev = float(steer_prev)
        for k in range(N):
            lo, hi = max(-max_steer, prev - max_rate * dt), min(max_steer, prev + max_rate * dt)
            out[k] = min(hi, max(lo, u[k]))
            prev = out[k]
        return out

    u = project(np.full(N, float(steer_prev)) if warm is None else np.asarray(warm, float)[:N].copy())
    for _ in range(int(iters)):
        u = project(u - step * (Hm @ u + gv))
    e_y_pred = ey0 + Ey @ u
    e_psi_pred = ep0 + Ep @ u
    cost = float(0.5 * u @ Hm @ u + gv @ u + q_y * np.sum((ey0[1:] - rk) ** 2) + q_psi * np.sum(ep0[1:] ** 2)
                 + r_rate * float(steer_prev) ** 2)
    return float(u[0]), {"u": u, "e_y": e_y_pred, "e_psi": e_psi_pred, "cost": cost}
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
    info = {"lat_clamped": False, "ttc": math.inf, "brake": False}
    steer, accel, v = float(steer), float(accel), float(v)
    if v > 0.1:
        d_max = math.atan(a_lat_max * wheelbase / (v * v))   # v² tan δ / L ≤ a_lat_max
        if abs(steer) > d_max:
            steer = math.copysign(d_max, steer)
            info["lat_clamped"] = True
    if gap is not None:
        closing = v - float(v_lead)
        if closing > 0:
            ttc = float(gap) / closing
            info["ttc"] = ttc
            if ttc < ttc_min:
                need = -closing ** 2 / (2.0 * max(float(gap) - d0, 0.5))
                need = max(need, a_brake) if need < a_brake else need   # giới hạn phanh của bộ lọc
                if need < accel:
                    accel = need
                info["brake"] = True
    return steer, accel, info
    # END BONUS
