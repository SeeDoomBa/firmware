#!/usr/bin/env python3
"""
Seedoomba pure pursuit + ultrasonic obstacle avoidance simulator.

Mirrors seedoomba_mission.c (G_NAV steps 30-33 + avoid_tick(), 2026-12-12):
  30  stop for fusion recal, then turn in place toward the target
      (TURN_MPS 0.06, slowed below 0.5 rad error, done at |err| < 5 deg)
  31  pure pursuit along the line leg-start -> target
      look-ahead = projection + PP_LOOKAHEAD_M (1.0, clamped at target),
      k = 2y/L^2, |k| <= 3 /m, port = v(1 - kW/2), stbd = v(1 + kW/2),
      tracks clamped to 0.15 m/s keeping the ratio, CRUISE_MPS 0.12,
      -> 32 when d < NAV_NEAR_M 0.5
  32  same, v = max(0.03, 0.12 d / near); done at d < 0.10 m or target behind
  33  stop
Obstacle reaction in 31/32 (P F S table, ultrasonic-module.md):
  front blocked < 500 mm, clear > 700 mm, side < 300 mm, missing = clear
  stop + WAIT 2 s -> TURN in place until front clear + 20 deg -> CLEAR 0.5 m
  0 1 0 more room (tie: target side) | 0 1 1 turn P | 1 1 0 turn S |
  1 1 1 back up 0.30 m then turn | turned 180 deg still blocked -> back up, retry
  give up: > 6 detours, > 2 m off line, leg time > 60 s + 3 x cruise time
Plant: tracks ramp 0.10 / 0.12 m/s^2 (motor_vel), 0.161 m/s max, 20 % skid in
turns, ~4 cm pose-estimate wander. HC-SR04 x3: +-12 deg cones, 60 ms slots
(front alone, then P+S), median of last 3, 2-400 cm.

Usage:
  python pp_sim.py --list
  python pp_sim.py -s bush                  # run + plot
  python pp_sim.py -s course --animate      # live animation
  python pp_sim.py --all --outdir plots     # every scenario, summary table + PNGs
  python pp_sim.py -s wall --set track_width=0.34 --set lookahead=0.8
"""
import argparse
import math
import os
import random
from collections import deque
from dataclasses import dataclass, field, fields

# --------------------------------------------------------------------------- params


@dataclass
class Params:
    dt: float = 0.02                 # control loop (motor task 20 ms)
    # robot / plant
    track_width: float = 0.375       # TRACK_WIDTH_M, track centre to centre (measured 2026-12-22:
                                     # 450 mm outside, 300 mm inside, 75 mm track links)
    body_r: float = 0.225            # body radius for clearance / sensor mount: half the
                                     # 450 mm outside track width (body is still a circle;
                                     # the robot's length is not in the sim yet)
    v_max_track: float = 0.161       # 83 RPM no-load
    accel: float = 0.10              # motor_vel ramp, speeding up (m/s^2)
    decel: float = 0.12              # motor_vel ramp, slowing down (m/s^2)
    skid: float = 0.20               # fraction of yaw rate lost when turning
    pose_wander: float = 0.04        # pose estimate error RMS (m), 0 = perfect
    recal_s: float = 2.0             # step 30 fusion recal stop
    # nav
    cruise: float = 0.12             # CRUISE_MPS
    track_clamp: float = 0.15
    lookahead: float = 1.0           # PP_LOOKAHEAD_M
    k_max: float = 3.0
    near: float = 0.5                # NAV_NEAR_M
    at_point: float = 0.10           # NAV_AT_POINT_M
    v_min_near: float = 0.03
    turn_mps: float = 0.06           # TURN_MPS
    turn_slow_rad: float = 0.5       # TURN_SLOW_RAD
    turn_min_frac: float = 0.3       # step 30 turn never slower than 0.3 x TURN_MPS
    turn_done_deg: float = 5.0       # NAV_TURN_OK_RAD
    # ultrasonic
    us_slot: float = 0.060
    us_listen: float = 0.030
    us_cone_deg: float = 12.0
    us_min: float = 0.02
    us_max: float = 4.0
    us_noise: float = 0.005          # 1-sigma range noise (m)
    us_dropout: float = 0.02         # probability a ping gets no echo
    side_mount_deg: float = 85.0     # P/S sensor angle from forward (measured: ~5 deg forward of 90)
    side_fwd: float = 0.17           # P/S sensor position, robot frame: forward of centre (m)
    side_lat: float = 0.10           # ... and out to the side (m). Front corners (2026-12-18);
                                     # mid-body (old default) = 0.017 / 0.199
    # avoidance
    front_block: float = 0.50
    front_clear: float = 0.70
    side_block: float = 0.30
    side_keepout: float = 0.35       # PP_SIDE_KEEPOUT_MM: no steering towards a side closer than this (0 = off)
    side_hold: float = 0.30          # PP_SIDE_HOLD_M: ... until this far past the last close reading
    side_push: float = 1.0           # PP_SIDE_PUSH_CURV: while that close, steer away at least this (1/m)
    wait_s: float = 2.0
    turn_extra_rad: float = 0.35     # AVOID_EXTRA_RAD (~20 deg)
    max_turn_rad: float = 3.14       # AVOID_MAX_TURN_RAD
    clear_dist: float = 0.5
    backup_dist: float = 0.30
    backup_mps: float = 0.06
    max_detours: int = 6
    max_off_line: float = 2.0
    leg_time_base: float = 60.0
    leg_time_factor: float = 3.0


def ms(t):
    """seconds -> integer ms (FreeRTOS ticks, 1 ms)"""
    return int(round(t * 1000))


def sensor_xy(P, x, y, yaw, side):
    """World position of an ultrasonic (side 0 front, +1 port, -1 starboard)."""
    if side == 0:
        fwd, lat = P.body_r, 0.0
    else:
        fwd, lat = P.side_fwd, side * P.side_lat
    c, s = math.cos(yaw), math.sin(yaw)
    return x + fwd * c - lat * s, y + fwd * s + lat * c


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# --------------------------------------------------------------------------- world


@dataclass
class Circle:
    x: float
    y: float
    r: float
    vanish_after_wait: float = None   # person walks away this long after the robot stops
    t_off: float = math.inf

    def active(self, t):
        return t < self.t_off

    def ray(self, px, py, dx, dy):
        fx, fy = px - self.x, py - self.y
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - self.r * self.r
        if c <= 0:
            return 0.0
        disc = b * b - c
        if disc < 0:
            return None
        t = -b - math.sqrt(disc)
        return t if t >= 0 else None

    def dist(self, px, py):
        return math.hypot(px - self.x, py - self.y) - self.r


@dataclass
class Wall:
    x1: float
    y1: float
    x2: float
    y2: float
    t_off: float = math.inf
    vanish_after_wait: float = None

    def active(self, t):
        return t < self.t_off

    def ray(self, px, py, dx, dy):
        ex, ey = self.x2 - self.x1, self.y2 - self.y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            return None
        wx, wy = self.x1 - px, self.y1 - py
        t = (wx * ey - wy * ex) / den
        u = (wx * dy - wy * dx) / den
        return t if t >= 0 and 0 <= u <= 1 else None

    def dist(self, px, py):
        ex, ey = self.x2 - self.x1, self.y2 - self.y1
        L2 = ex * ex + ey * ey
        u = max(0.0, min(1.0, ((px - self.x1) * ex + (py - self.y1) * ey) / L2))
        return math.hypot(px - self.x1 - u * ex, py - self.y1 - u * ey)


class Ultrasonic:
    def __init__(self, name, side):
        self.name = name
        self.side = side                  # 0 front, +1 port, -1 starboard
        self.hist = deque(maxlen=3)
        self.filtered = None              # metres, None = no valid echo
        self.raw = None

    def ping(self, pose, obstacles, t, P, rng):
        x, y, yaw = pose
        a = yaw + self.side * math.radians(P.side_mount_deg)
        sx, sy = sensor_xy(P, x, y, yaw, self.side)
        cone = math.radians(P.us_cone_deg)
        best = math.inf
        n = 9
        for i in range(n):
            ang = a + cone * (2 * i / (n - 1) - 1)
            dx, dy = math.cos(ang), math.sin(ang)
            for ob in obstacles:
                if not ob.active(t):
                    continue
                d = ob.ray(sx, sy, dx, dy)
                if d is not None and d < best:
                    best = d
        if best > P.us_max or rng.random() < P.us_dropout:
            val = math.inf
        else:
            val = max(P.us_min, best + rng.gauss(0, P.us_noise))
        self.raw = val
        self.hist.append(val)
        med = sorted(self.hist)[len(self.hist) // 2]
        self.filtered = med if math.isfinite(med) else None


# --------------------------------------------------------------------------- controller


class Nav:
    """Line-for-line port of seedoomba_mission.c G_NAV (steps 30-33),
    pure_pursuit(), read_obstacles(), avoid_direction() and avoid_tick().
    C names in comments. tick() returns (port, stbd) when the firmware calls
    drive()/drive_stop() that tick, or None when it calls nothing (the motor
    task then keeps the previous setpoint, as on the robot)."""

    def __init__(self, P, on_wait=None):
        self.P = P
        self.on_wait = on_wait or (lambda t: None)
        # static in the C file: kept across legs
        self.obst_f = self.obst_p = self.obst_s = False
        self.dist_p = self.dist_s = None      # mm, None = UINT32_MAX
        self.av = "NONE"
        self.detours = 0
        self.events = []

    # nav_start()
    def start(self, pose, target, t):
        P = self.P
        self.sx, self.sy = pose[0], pose[1]          # leg_x, leg_y = fs
        self.tx, self.ty = target
        dx, dy = self.tx - self.sx, self.ty - self.sy
        self.leg_len = math.hypot(dx, dy)
        self.ux, self.uy = (dx / self.leg_len, dy / self.leg_len) if self.leg_len > 1e-3 else (1.0, 0.0)
        self.t0 = t                                   # leg_t0 (s, for display)
        self.t0_ms = ms(t)
        # leg_timeout_ms = LEG_TIMEOUT_BASE_MS + (uint32_t)(3000 * len / CRUISE_MPS)
        self.time_limit_ms = int(P.leg_time_base * 1000) + int(
            P.leg_time_factor * 1000 * self.leg_len / P.cruise)
        self.time_limit = self.time_limit_ms / 1000
        self.av = "NONE"
        self.detours = 0                              # av_tries
        self.blocked = False                          # nav_blocked
        self.hold_p = self.hold_s = None              # side_*_hold: where last seen close
        self.step = 30
        self.step_t0 = ms(t)
        self.max_off = 0.0
        self.give_up_reason = None
        self.events = []

    def go(self, step, t):
        self.step = step
        self.step_t0 = ms(t)

    # helpers -----------------------------------------------------------------
    def nav_dist(self, pose):
        return math.hypot(self.tx - pose[0], self.ty - pose[1])

    def nav_heading_err(self, pose):
        return wrap(math.atan2(self.ty - pose[1], self.tx - pose[0]) - pose[2])

    def leg_offline(self, pose):
        lx, ly = self.tx - self.sx, self.ty - self.sy
        L = math.hypot(lx, ly)
        if L < 1e-3:
            return 0.0
        return abs(((pose[0] - self.sx) * ly - (pose[1] - self.sy) * lx) / L)

    # pure_pursuit(v)
    def pursuit(self, pose, v):
        P = self.P
        x, y, yaw = pose
        px, py = self.tx, self.ty
        if self.leg_len > 1e-3:
            along = (x - self.sx) * self.ux + (y - self.sy) * self.uy
            s = along + P.lookahead
            if s < self.leg_len:
                px, py = self.sx + s * self.ux, self.sy + s * self.uy
        dx, dy = px - x, py - y
        c, sn = math.cos(yaw), math.sin(yaw)
        y_r = -sn * dx + c * dy
        L2 = dx * dx + dy * dy
        k = 2.0 * y_r / L2 if L2 > 1e-4 else 0.0
        k = max(-P.k_max, min(P.k_max, k))
        # steering rule: never steer towards a side that has something close,
        # until the robot is side_hold past the last close reading
        keep = int(round(P.side_keepout * 1000))
        if self.dist_s is not None and self.dist_s < keep:
            self.hold_s = (x, y)
        elif self.hold_s is not None and math.hypot(x - self.hold_s[0], y - self.hold_s[1]) > P.side_hold:
            self.hold_s = None
        if self.dist_p is not None and self.dist_p < keep:
            self.hold_p = (x, y)
        elif self.hold_p is not None and math.hypot(x - self.hold_p[0], y - self.hold_p[1]) > P.side_hold:
            self.hold_p = None
        s_close = self.dist_s is not None and self.dist_s < keep
        p_close = self.dist_p is not None and self.dist_p < keep
        if s_close and p_close:
            k = 0.0                    # both sides close: straight
        else:
            if s_close:
                k = max(k, P.side_push)          # starboard close: veer left
            elif self.hold_s is not None and k < 0.0:
                k = 0.0                          # just passed it: no right turn yet
            if p_close:
                k = min(k, -P.side_push)         # port close: veer right
            elif self.hold_p is not None and k > 0.0:
                k = 0.0
        port = v * (1.0 - k * P.track_width * 0.5)
        stbd = v * (1.0 + k * P.track_width * 0.5)
        m = max(abs(port), abs(stbd))
        if m > P.track_clamp:
            port, stbd = port * P.track_clamp / m, stbd * P.track_clamp / m
        self.la_point = (px, py)
        return port, stbd

    # read_obstacles(): filtered_mm (uint16) vs thresholds in mm
    def read_obstacles(self, us):
        P = self.P

        def mm(u):
            return None if u.filtered is None else int(u.filtered * 1000)
        f = mm(us["F"])
        lim = P.front_clear if self.obst_f else P.front_block
        self.obst_f = f is not None and f < int(round(lim * 1000))
        self.dist_p, self.dist_s = mm(us["P"]), mm(us["S"])
        side = int(round(P.side_block * 1000))
        self.obst_p = self.dist_p is not None and self.dist_p < side
        self.obst_s = self.dist_s is not None and self.dist_s < side

    # avoid_direction(): +1 turn left (P), -1 right (S)
    def avoid_direction(self, pose):
        if self.obst_p and not self.obst_s:
            return -1
        if self.obst_s and not self.obst_p:
            return 1
        big = 2 ** 32 - 1
        dp = big if self.dist_p is None else self.dist_p
        ds = big if self.dist_s is None else self.dist_s
        if dp != ds:
            return 1 if dp > ds else -1
        return 1 if self.nav_heading_err(pose) >= 0.0 else -1

    def ev(self, t, pose, txt):
        self.events.append((t, pose[0], pose[1], txt))

    def start_turn(self, pose):
        self.av = "TURN"
        self.dir = self.avoid_direction(pose)
        self.yaw0 = pose[2]
        self.turned = 0.0              # av_turned: added up tick by tick (180 deg fix)
        self.clear_seen = False

    # avoid_tick(): True while it drives the motors -> returns (handled, cmd)
    def avoid_tick(self, t, pose, us):
        P = self.P
        x, y, yaw = pose
        self.read_obstacles(us)
        off = self.leg_offline(pose)
        self.max_off = max(self.max_off, off)
        if off > P.max_off_line or ms(t) - self.t0_ms > self.time_limit_ms:
            if not self.blocked:
                self.give_up_reason = (f"{off:.2f} m off line" if off > P.max_off_line
                                       else f"leg time > {self.time_limit:.0f} s")
                self.ev(t, pose, "gave up: " + self.give_up_reason)
            self.blocked = True
            return True, (0.0, 0.0)

        if self.av == "NONE":
            if not self.obst_f:
                return False, None
            self.detours += 1
            if self.detours > P.max_detours:
                self.blocked = True
                self.give_up_reason = f"> {P.max_detours} detours"
                self.ev(t, pose, "gave up: " + self.give_up_reason)
                return True, (0.0, 0.0)
            self.ev(t, pose, f"obstacle P{int(self.obst_p)} F1 S{int(self.obst_s)}, detour {self.detours}")
            self.av = "WAIT"
            self.t_wait = t
            self.t_wait_ms = ms(t)
            self.on_wait(t)
            return True, (0.0, 0.0)

        if self.av == "WAIT":
            if not self.obst_f:
                self.av = "NONE"
                self.detours -= 1
                self.ev(t, pose, "cleared during wait")
                return False, (0.0, 0.0)      # drive_stop() was called first
            if ms(t) - self.t_wait_ms < int(P.wait_s * 1000):
                return True, (0.0, 0.0)
            self.bx, self.by = x, y
            if self.obst_p and self.obst_s:
                self.av = "BACK"
                self.ev(t, pose, "P F S all blocked: back up")
            else:
                self.start_turn(pose)
                self.ev(t, pose, f"turn {'P' if self.dir > 0 else 'S'}")
            return True, (0.0, 0.0)

        if self.av == "BACK":
            cmd = (-P.v_min_near * 2.0, -P.v_min_near * 2.0)
            if math.hypot(x - self.bx, y - self.by) >= P.backup_dist:
                self.start_turn(pose)
                self.ev(t, pose, f"backed up, turn {'P' if self.dir > 0 else 'S'}")
            return True, cmd

        if self.av == "TURN":
            cmd = (-self.dir * P.turn_mps, self.dir * P.turn_mps)
            # yaw_turned(): the plain heading difference wraps at 180 deg and
            # never reaches max_turn_rad, so add up the turn every tick
            self.turned += self.dir * wrap(yaw - self.yaw0)
            self.yaw0 = yaw
            if not self.obst_f and not self.clear_seen:
                self.clear_seen = True
                self.clear_yaw = yaw
            if self.clear_seen and abs(wrap(yaw - self.clear_yaw)) >= P.turn_extra_rad:
                self.av = "CLEAR"
                self.cx, self.cy = x, y
            elif not self.clear_seen and self.turned >= P.max_turn_rad:
                self.av = "BACK"
                self.bx, self.by = x, y
                self.ev(t, pose, "turned 180 deg, still blocked: back up")
            return True, cmd

        if self.av == "CLEAR":
            if self.obst_f:
                self.av = "NONE"
                return self.avoid_tick(t, pose, us)
            cmd = (P.cruise, P.cruise)
            if math.hypot(x - self.cx, y - self.cy) >= P.clear_dist:
                self.av = "NONE"
                return False, cmd
            return True, cmd
        return False, None

    # nav_tick() -----------------------------------------------------------------
    def tick(self, t, pose, us):
        P = self.P
        st = self.step
        if st == 30:
            if ms(t) - self.step_t0 < int(P.recal_s * 1000):   # CAL_SETTLE_MS / calibrating
                return (0.0, 0.0)
            e = self.nav_heading_err(pose)
            if abs(e) < math.radians(P.turn_done_deg):
                self.go(31, t)
                return None
            w = P.turn_mps * min(1.0, max(P.turn_min_frac, abs(e) / P.turn_slow_rad))
            return (-w, w) if e > 0 else (w, -w)

        if st in (31, 32):
            handled, cmd = self.avoid_tick(t, pose, us)
            if handled:
                if self.blocked:
                    self.go(33, t)
                return cmd
            # a drive() issued inside avoid_tick before returning false is
            # overwritten by pure_pursuit() in the same tick
            if st == 31:
                cmd = self.pursuit(pose, P.cruise)
                if self.nav_dist(pose) < P.near:
                    self.go(32, t)
                return cmd
            cmd = self.pursuit(pose, max(P.v_min_near, P.cruise * self.nav_dist(pose) / P.near))
            if self.nav_dist(pose) < P.at_point or abs(self.nav_heading_err(pose)) > 1.5707963:
                self.go(33, t)
            return cmd

        if st == 33:
            return (0.0, 0.0)
        return (0.0, 0.0)


# --------------------------------------------------------------------------- simulation


@dataclass
class LegResult:
    target: tuple
    outcome: str
    end_err: float
    max_xtrack: float
    detours: int
    min_clear: float
    duration: float
    reason: str = None
    events: list = field(default_factory=list)


def ramp(v, cmd, P):
    cmd = max(-P.v_max_track, min(P.v_max_track, cmd))
    if v * cmd < 0:
        cmd = 0.0                      # reversal ramps down through 0 first
    rate = P.accel if abs(cmd) > abs(v) and cmd * v >= 0 else P.decel
    step = rate * P.dt
    return cmd if abs(cmd - v) <= step else v + math.copysign(step, cmd - v)


class Sim:
    """One simulation, advanced with step(). Obstacles / waypoints / Params may be
    changed between steps (the live viewer does this)."""

    def __init__(self, scn, P, seed=1, keep_log=True):
        self.P = P
        self.rng = random.Random(seed)
        self.obstacles = list(scn["obstacles"])
        for ob in self.obstacles:
            ob.t_off = math.inf
        self.start_pose = tuple(scn["start"])
        self.x, self.y, self.yaw = self.start_pose
        self.vp = self.vs = 0.0
        self.ox = self.oy = 0.0                 # pose estimate offset (random walk)
        self.us = {"F": Ultrasonic("F", 0), "P": Ultrasonic("P", 1), "S": Ultrasonic("S", -1)}
        self.slot_groups = [["F"], ["P", "S"]]
        self.slot_i, self.next_slot, self.pending = 0, 0.0, None
        self.nav = Nav(P, self._on_wait)
        self.waypoints = list(scn["waypoints"])
        self.wi = 0
        self.legs = []
        self.log = [] if keep_log else None
        self.t = 0.0
        self.collided = False
        self.collisions = 0
        self.in_contact = False
        self.clearance = math.inf
        self.cmd = (0.0, 0.0)
        self.leg_min_clear, self.leg_max_xt = math.inf, 0.0
        self.idle = not self.waypoints
        if not self.idle:
            self.nav.start(self.est(), self.waypoints[0], 0.0)

    def _on_wait(self, t):
        for ob in self.obstacles:
            if ob.vanish_after_wait is not None and math.isinf(ob.t_off):
                ob.t_off = t + ob.vanish_after_wait

    def est(self):
        return (self.x + self.ox, self.y + self.oy, self.yaw)

    def add_waypoint(self, p):
        self.waypoints.append(tuple(p))
        if self.idle:
            self.idle = False
            self.nav.start(self.est(), self.waypoints[self.wi], self.t)
            self.leg_min_clear, self.leg_max_xt = math.inf, 0.0

    def step(self):
        P, t = self.P, self.t
        est = self.est()

        # ultrasonic schedule: slot start -> 30 ms listen -> read
        if t >= self.next_slot - 1e-9:
            self.pending = (t + P.us_listen, self.slot_groups[self.slot_i])
            self.slot_i ^= 1
            self.next_slot += P.us_slot
        if self.pending and t >= self.pending[0] - 1e-9:
            for n in self.pending[1]:
                self.us[n].ping((self.x, self.y, self.yaw), self.obstacles, t, P, self.rng)
            self.pending = None

        nav = self.nav
        if self.idle:
            cmd_p = cmd_s = 0.0
        else:
            c = nav.tick(t, est, self.us)
            cmd_p, cmd_s = self.cmd if c is None else c
            stopped = abs(self.vp) < 0.002 and abs(self.vs) < 0.002
            done = nav.step == 33 and stopped and not nav.blocked
            blocked = nav.step == 33 and stopped and nav.blocked
            if done or blocked:
                tx, ty = self.waypoints[self.wi]
                self.legs.append(LegResult(
                    target=(tx, ty), outcome="reached" if done else "blocked",
                    end_err=math.hypot(tx - self.x, ty - self.y), max_xtrack=self.leg_max_xt,
                    detours=nav.detours, min_clear=self.leg_min_clear,
                    duration=t - nav.t0, reason=nav.give_up_reason, events=nav.events))
                self.wi += 1
                cmd_p = cmd_s = 0.0
                if self.wi >= len(self.waypoints):
                    self.idle = True
                else:
                    nav.start(est, self.waypoints[self.wi], t)
                    self.leg_min_clear, self.leg_max_xt = math.inf, 0.0
        self.cmd = (cmd_p, cmd_s)

        # plant
        self.vp, self.vs = ramp(self.vp, cmd_p, P), ramp(self.vs, cmd_s, P)
        v = (self.vp + self.vs) / 2
        w = (self.vs - self.vp) / P.track_width * (1 - P.skid)
        self.x += v * math.cos(self.yaw + w * P.dt / 2) * P.dt
        self.y += v * math.sin(self.yaw + w * P.dt / 2) * P.dt
        self.yaw = wrap(self.yaw + w * P.dt)
        if P.pose_wander > 0:
            alpha = 0.999
            sig = P.pose_wander / math.sqrt(2) * math.sqrt(1 - alpha ** 2)
            self.ox = alpha * self.ox + self.rng.gauss(0, sig)
            self.oy = alpha * self.oy + self.rng.gauss(0, sig)
        else:
            self.ox = self.oy = 0.0

        # metrics (truth)
        clr = min((ob.dist(self.x, self.y) for ob in self.obstacles if ob.active(t)),
                  default=math.inf) - P.body_r
        self.clearance = clr
        self.leg_min_clear = min(self.leg_min_clear, clr)
        if clr < 0:
            self.collided = True
            if not self.in_contact:
                self.collisions += 1
        self.in_contact = clr < 0
        if not self.idle and nav.step in (31, 32):
            self.leg_max_xt = max(self.leg_max_xt,
                                  abs(nav.ux * (self.y - nav.sy) - nav.uy * (self.x - nav.sx)))
        if self.log is not None:
            u = self.us
            self.log.append((t, self.x, self.y, self.yaw, est[0], est[1],
                             None if self.idle else nav.step, None if self.idle else nav.av,
                             u["F"].filtered, u["P"].filtered, u["S"].filtered, cmd_p, cmd_s))
        self.t = t + P.dt


def run(scn, P, seed=1, t_max=None):
    sim = Sim(scn, P, seed)
    t_max = t_max or 120 + sum(
        P.leg_time_base + P.leg_time_factor * 10 / P.cruise for _ in scn["waypoints"])
    while sim.t < t_max and not sim.idle:
        sim.step()
    return {"legs": sim.legs, "log": sim.log, "collided": sim.collided, "t_end": sim.t,
            "timed_out": not sim.idle}


# --------------------------------------------------------------------------- scenarios


def scenarios():
    E = 0.0
    return {
        "clear": dict(
            desc="4 m square, no obstacles (pure pursuit + turns only)",
            start=(0, 0, math.pi / 2), waypoints=[(4, 0), (4, 4), (0, 4), (0, 0)],
            obstacles=[]),
        "posts": dict(
            desc="6 m leg, two thin posts on/near the line",
            start=(0, 0, E), waypoints=[(6, 0)],
            obstacles=[Circle(2.0, 0.05, 0.05), Circle(4.2, -0.10, 0.05)]),
        "bush": dict(
            desc="6 m leg, 1.2 m bush across the line",
            start=(0, 0, E), waypoints=[(6, 0)],
            obstacles=[Circle(3.0, 0.10, 0.60)]),
        "person": dict(
            desc="person on the line walks away 1 s into the wait (expect no detour)",
            start=(0, 0, E), waypoints=[(5, 0)],
            obstacles=[Circle(2.5, 0.0, 0.25, vanish_after_wait=1.0)]),
        "beside": dict(
            desc="post beside the path, 0.11 m body clearance (expect no reaction)",
            start=(0, 0, E), waypoints=[(6, 0)],
            obstacles=[Circle(3.0, 0.36, 0.05)]),
        "gap": dict(
            desc="obstacle with a wall on its starboard side (PFS 0 1 1 -> turn P)",
            start=(0, 0, E), waypoints=[(6, 0)],
            obstacles=[Circle(2.6, 0.0, 0.25), Wall(1.6, -0.45, 3.4, -0.45)]),
        "fence": dict(
            desc="post, then a fence beside the line on the detour side (steering rule)",
            start=(0, 0, E), waypoints=[(7, 0)],
            obstacles=[Circle(2.5, 0.0, 0.2), Wall(3.0, 0.45, 5.0, 0.45)]),
        "wall": dict(
            desc="wall across the leg (expect give up)",
            start=(0, 0, E), waypoints=[(6, 0)],
            obstacles=[Wall(3.0, -4.0, 3.0, 4.0)]),
        "course": dict(
            desc="multi-point mission with posts, a bush and a hedge, then home",
            start=(0, 0, math.pi / 2),
            waypoints=[(5, 0), (5, 5), (0, 5), (0, 0)],
            obstacles=[Circle(2.5, 0.05, 0.05), Circle(5.1, 2.5, 0.55),
                       Wall(2.0, 5.3, 3.0, 4.7), Circle(0.4, 2.0, 0.08)]),
    }


# --------------------------------------------------------------------------- output


def summary(name, res):
    rows = []
    for i, L in enumerate(res["legs"]):
        rows.append(f"  leg {i + 1} -> ({L.target[0]:.1f},{L.target[1]:.1f}) {L.outcome:7s}"
                    f" err {L.end_err * 100:5.1f} cm  xtrack {L.max_xtrack * 100:5.1f} cm"
                    f"  detours {L.detours}  min clear "
                    f"{'  -  ' if math.isinf(L.min_clear) else f'{L.min_clear:5.2f}'} m"
                    f"  {L.duration:5.1f} s" + (f"  ({L.reason})" if L.reason else ""))
    flag = "  COLLISION" if res["collided"] else ""
    flag += "  TIMED OUT" if res["timed_out"] else ""
    return f"{name}: {res['t_end']:.1f} s{flag}\n" + "\n".join(rows)


def draw_world(ax, scn, P):
    import matplotlib.patches as mp
    for ob in scn["obstacles"]:
        if isinstance(ob, Circle):
            ax.add_patch(mp.Circle((ob.x, ob.y), ob.r, color="#8a6d3b",
                                   alpha=0.35 if ob.vanish_after_wait else 0.8))
        else:
            ax.plot([ob.x1, ob.x2], [ob.y1, ob.y2], color="#5a4a3a", lw=4)
    pts = [scn["start"][:2]] + list(scn["waypoints"])
    ax.plot([p[0] for p in pts], [p[1] for p in pts], "--", color="0.6", lw=1, label="legs")
    ax.plot([p[0] for p in scn["waypoints"]], [p[1] for p in scn["waypoints"]],
            "o", color="#2e7d32", ms=7, label="waypoints")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")


def robot_patches(ax, x, y, yaw, P, us_vals=None):
    import matplotlib.patches as mp
    arts = [ax.add_patch(mp.Circle((x, y), P.body_r, fill=False, color="#1565c0", lw=1.5))]
    arts += ax.plot([x, x + P.body_r * math.cos(yaw)], [y, y + P.body_r * math.sin(yaw)],
                    color="#1565c0", lw=2)
    side = math.radians(P.side_mount_deg)
    for i, (m, sd) in enumerate(((0.0, 0), (side, 1), (-side, -1))):
        a = yaw + m
        sx, sy = sensor_xy(P, x, y, yaw, sd)
        r = P.us_max if us_vals is None or us_vals[i] is None else us_vals[i]
        r = min(r, 1.5)
        c = "#c62828" if us_vals and us_vals[i] is not None and (
            us_vals[i] < (P.front_block if i == 0 else P.side_block)) else "#ffa000"
        arts.append(ax.add_patch(mp.Wedge((sx, sy), r, math.degrees(a) - P.us_cone_deg,
                                          math.degrees(a) + P.us_cone_deg, color=c, alpha=0.25)))
    return arts


def plot(name, scn, res, P, save=None):
    import matplotlib
    if save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 7))
    draw_world(ax, scn, P)
    log = res["log"]
    ax.plot([r[1] for r in log], [r[2] for r in log], color="#1565c0", lw=1.8, label="true path")
    ax.plot([r[4] for r in log], [r[5] for r in log], color="#1565c0", lw=0.6, alpha=0.4,
            label="estimate")
    for L in res["legs"]:
        for (t, ex, ey, txt) in L.events:
            if txt.startswith("detour") or txt.startswith("gave"):
                ax.plot(ex, ey, "x", color="#c62828", ms=9, mew=2)
                ax.annotate(txt, (ex, ey), textcoords="offset points", xytext=(6, 6),
                            fontsize=7, color="#c62828")
    if log:
        r = log[-1]
        robot_patches(ax, r[1], r[2], r[3], P, (r[8], r[9], r[10]))
    ax.set_title(f"{name}: {scn['desc']}", fontsize=10)
    ax.legend(loc="best", fontsize=8)
    txt = summary(name, res).split("\n", 1)[-1].replace("  leg", "leg")
    fig.text(0.01, 0.01, txt, fontsize=7, family="monospace", va="bottom")
    fig.tight_layout(rect=(0, 0.06 + 0.02 * len(res["legs"]), 1, 1))
    if save:
        fig.savefig(save, dpi=130)
        plt.close(fig)
    else:
        plt.show()


def animate(name, scn, res, P, speed=8.0):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, ax = plt.subplots(figsize=(9, 7))
    draw_world(ax, scn, P)
    log = res["log"]
    xs = [r[1] for r in log]
    ys = [r[2] for r in log]
    ax.set_xlim(min(xs + [p[0] for p in scn["waypoints"]]) - 1.5,
                max(xs + [p[0] for p in scn["waypoints"]]) + 1.5)
    ax.set_ylim(min(ys + [p[1] for p in scn["waypoints"]]) - 1.5,
                max(ys + [p[1] for p in scn["waypoints"]]) + 1.5)
    path, = ax.plot([], [], color="#1565c0", lw=1.8)
    info = ax.text(0.01, 0.99, "", transform=ax.transAxes, va="top", family="monospace",
                   fontsize=8)
    stride = max(1, int(speed * 0.05 / P.dt))
    frames = range(0, len(log), stride)
    dyn = []
    obs_art = [p for p in ax.patches]

    def upd(i):
        for a in dyn:
            a.remove()
        dyn.clear()
        r = log[i]
        path.set_data(xs[:i + 1], ys[:i + 1])
        dyn.extend(robot_patches(ax, r[1], r[2], r[3], P, (r[8], r[9], r[10])))
        for ob, art in zip([o for o in scn["obstacles"] if isinstance(o, Circle)], obs_art):
            art.set_visible(ob.active(r[0]))
        f = lambda v: " -- " if v is None else f"{v:4.2f}"
        info.set_text(f"t {r[0]:6.1f} s  step {r[6]}  avoid {r[7]}\n"
                      f"F {f(r[8])}  P {f(r[9])}  S {f(r[10])} m\n"
                      f"port {r[11]:+.3f}  stbd {r[12]:+.3f} m/s")
        return [path, info] + dyn

    anim = FuncAnimation(fig, upd, frames=frames, interval=50, blit=False, repeat=False)
    ax.set_title(f"{name}: {scn['desc']}  ({speed:g}x)", fontsize=10)
    plt.show()
    return anim


# --------------------------------------------------------------------------- CLI


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-s", "--scenario", default="course")
    ap.add_argument("--list", action="store_true", help="list scenarios")
    ap.add_argument("--all", action="store_true", help="run every scenario, save PNGs")
    ap.add_argument("--outdir", default="sim_plots")
    ap.add_argument("--save", help="save the plot to this PNG instead of showing it")
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--animate", action="store_true")
    ap.add_argument("--speed", type=float, default=8.0, help="animation speed-up")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--ideal", action="store_true", help="no sensor noise/dropout, no pose wander")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VAL",
                    help="override a parameter, e.g. --set lookahead=0.8")
    a = ap.parse_args()

    P = Params()
    types = {f.name: f.type for f in fields(Params)}
    for kv in a.set:
        k, v = kv.split("=", 1)
        if k not in types:
            ap.error(f"unknown parameter {k}; choose from: {', '.join(types)}")
        setattr(P, k, int(v) if types[k] in (int, "int") else float(v))
    if a.ideal:
        P.us_noise = P.us_dropout = P.pose_wander = 0.0

    S = scenarios()
    if a.list:
        for k, v in S.items():
            print(f"{k:8s} {v['desc']}")
        return
    names = list(S) if a.all else [a.scenario]
    for n in names:
        if n not in S:
            ap.error(f"unknown scenario {n}; try --list")
    if a.all:
        os.makedirs(a.outdir, exist_ok=True)
    for n in names:
        scn = S[n]
        res = run(scn, P, a.seed)
        print(summary(n, res))
        if a.all:
            plot(n, scn, res, P, save=os.path.join(a.outdir, f"{n}.png"))
        elif a.animate:
            animate(n, scn, res, P, a.speed)
        elif not a.no_plot:
            plot(n, scn, res, P, save=a.save)


if __name__ == "__main__":
    main()