#!/usr/bin/env python3
"""
remeber to install pygame-ce
Seedoomba live simulator - interactive, real time, on top of pp_sim.py.

    py -m pip install pygame-ce        (or: pip install pygame-ce)
    python pp_live.py                # starts on the "course" scenario
    python pp_live.py -s bush

Mouse (on the map)
  left click        place with the current tool (see keys 1-4)
  left drag         wall tool: draw a wall
  right click       delete the obstacle or pending waypoint under the cursor
  middle drag       pan                 wheel   zoom
Keys
  1 post  2 wall  3 person (walks away 1 s after the robot stops)  4 waypoint
  [ / ]   post / person radius
  space   pause      . (period) single step while paused
  + / -   sim speed (0.25x .. 32x)
  R       restart run (keeps your obstacles and waypoints)
  S       move the start to the cursor (Shift+S: rotate start heading 45 deg)
  Tab     next built-in scenario (Shift+Tab previous)
  Backspace  clear obstacles      C  clear waypoints
  T       toggle trail      E  toggle estimate trail      L  toggle look-ahead
  H       hide/show help    Esc  quit
Panel sliders change Params live (the robot reacts immediately).
"""
import argparse
import copy
import math
import sys
from collections import deque

try:
    import pygame                      # pygame-ce or pygame
except ImportError:
    sys.exit("pygame not found - install it with:  py -m pip install pygame-ce")

import pp_sim as ps

if not hasattr(ps, "Sim"):
    sys.exit(f"{ps.__file__} is the old version (no Sim class). Replace it with the updated "
             "pp_sim.py - your browser may have saved the new one as 'pp_sim (1).py'.")

W, H = 1360, 860
PANEL_W = 400
MAP_W = W - PANEL_W

BG = (246, 245, 240)
GRID = (226, 224, 216)
GRID_M = (205, 202, 192)
INK = (40, 40, 44)
MUTED = (120, 120, 126)
BLUE = (21, 101, 192)
BLUE_L = (144, 186, 230)
GREEN = (46, 125, 50)
RED = (198, 40, 40)
AMBER = (255, 160, 0)
BROWN = (138, 109, 59)
WALLC = (90, 74, 58)
PANEL = (255, 255, 255)
PURPLE = (123, 31, 162)

STEP_NAMES = {30: "30 TURN TO TARGET", 31: "31 PURSUIT", 32: "32 APPROACH",
              33: "33 STOP", "BLOCKED": "BLOCKED (skip point)", None: "IDLE (add waypoints)"}

SLIDERS = [
    # key, label, min, max, step, fmt
    ("lookahead", "look-ahead L", 0.2, 2.5, 0.05, "{:.2f} m"),
    ("cruise", "cruise speed", 0.03, 0.161, 0.005, "{:.3f} m/s"),
    ("k_max", "max curvature", 0.5, 6.0, 0.1, "{:.1f} /m"),
    ("track_width", "track width W", 0.20, 0.45, 0.01, "{:.2f} m"),
    ("skid", "skid in turns", 0.0, 0.5, 0.01, "{:.0%}"),
    ("front_block", "front blocked <", 0.20, 1.20, 0.01, "{:.2f} m"),
    ("front_clear", "front clear >", 0.25, 1.50, 0.01, "{:.2f} m"),
    ("side_block", "side blocked <", 0.10, 0.80, 0.01, "{:.2f} m"),
    ("side_mount_deg", "side sensor angle", 20, 90, 1, "{:.0f} deg"),
    ("side_keepout", "side keep-out (0=off)", 0.0, 0.8, 0.01, "{:.2f} m"),
    ("side_push", "side push-away", 0.0, 3.0, 0.1, "{:.1f} /m"),
    ("us_cone_deg", "sensor half-cone", 5, 30, 1, "{:.0f} deg"),
    ("wait_s", "wait before detour", 0.0, 6.0, 0.1, "{:.1f} s"),
    ("turn_extra_rad", "extra turn", 0.0, 1.0, 0.01, "{:.2f} rad"),
    ("clear_dist", "clear distance", 0.1, 1.5, 0.05, "{:.2f} m"),
    ("pose_wander", "pose error RMS", 0.0, 0.5, 0.01, "{:.2f} m"),
]

TOOLS = {1: "post", 2: "wall", 3: "person", 4: "waypoint"}
SPEEDS = [0.25, 0.5, 1, 2, 4, 8, 16, 32]


class Live:
    def __init__(self, scenario, seed):
        pygame.init()
        pygame.display.set_caption("Seedoomba live sim - pure pursuit + ultrasonic avoidance")
        self.screen = pygame.display.set_mode((W, H))
        self.clock = pygame.time.Clock()
        self.f = pygame.font.Font(None, 20)
        self.fs = pygame.font.Font(None, 17)
        self.fb = pygame.font.Font(None, 26)
        self.P = ps.Params()
        self.seed = seed
        self.scn_names = list(ps.scenarios())
        self.scn_i = self.scn_names.index(scenario)
        self.tool = 1
        self.post_r = 0.08
        self.person_r = 0.25
        self.speed_i = SPEEDS.index(2)
        self.paused = False
        self.show_trail = self.show_est = self.show_la = self.show_help = True
        self.scale = 90.0
        self.cx, self.cy = 3.0, 1.5
        self.drag_wall = None
        self.pan = None
        self.slider_drag = None
        self.load_scenario(self.scn_i)

    # ---------------------------------------------------------------- setup
    def load_scenario(self, i):
        self.scn_i = i % len(self.scn_names)
        name = self.scn_names[self.scn_i]
        scn = ps.scenarios()[name]
        self.scn_desc = scn["desc"]
        self.start = tuple(scn["start"])
        self.obstacles = scn["obstacles"]
        self.waypoints = list(scn["waypoints"])
        self.fit_view()
        self.restart()

    def fit_view(self):
        pts = [self.start[:2]] + self.waypoints
        for o in self.obstacles:
            pts += [(o.x, o.y)] if isinstance(o, ps.Circle) else [(o.x1, o.y1), (o.x2, o.y2)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        self.cx, self.cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        span_x, span_y = max(xs) - min(xs) + 3, max(ys) - min(ys) + 3
        self.scale = max(30.0, min(160.0, MAP_W / span_x, H / span_y))

    def restart(self):
        scn = {"start": self.start, "obstacles": self.obstacles, "waypoints": self.waypoints}
        self.sim = ps.Sim(scn, self.P, self.seed, keep_log=False)
        self.obstacles = self.sim.obstacles       # same list, edits go live
        self.trail = deque(maxlen=20000)
        self.etrail = deque(maxlen=20000)
        self.events = deque(maxlen=8)
        self.seen_events = 0
        self.acc = 0.0

    # ---------------------------------------------------------------- coords
    def w2s(self, x, y):
        return (int(MAP_W / 2 + (x - self.cx) * self.scale), int(H / 2 - (y - self.cy) * self.scale))

    def s2w(self, sx, sy):
        return ((sx - MAP_W / 2) / self.scale + self.cx, -(sy - H / 2) / self.scale + self.cy)

    # ---------------------------------------------------------------- input
    def slider_rects(self):
        rects = []
        y0 = H - 22 * len(SLIDERS) - 12
        for i, s in enumerate(SLIDERS):
            y = y0 + i * 22
            rects.append((s, pygame.Rect(MAP_W + 165, y + 6, PANEL_W - 250, 8), y))
        return rects

    def set_slider(self, s, rect, mx):
        key, _, lo, hi, st, _ = s
        u = max(0.0, min(1.0, (mx - rect.x) / rect.w))
        v = round((lo + u * (hi - lo)) / st) * st
        setattr(self.P, key, int(v) if isinstance(getattr(self.P, key), int) else float(v))
        if key == "front_block" and self.P.front_clear < self.P.front_block:
            self.P.front_clear = self.P.front_block
        if key == "front_clear" and self.P.front_block > self.P.front_clear:
            self.P.front_block = self.P.front_clear

    def hit_obstacle(self, wx, wy):
        best, bi = 0.25, None
        for i, o in enumerate(self.obstacles):
            d = max(0.0, o.dist(wx, wy))
            if d < best:
                best, bi = d, i
        return bi

    def handle(self, ev):
        if ev.type == pygame.QUIT:
            return False
        if ev.type == pygame.KEYDOWN:
            k, mods = ev.key, pygame.key.get_mods()
            shift = mods & pygame.KMOD_SHIFT
            if k == pygame.K_ESCAPE:
                return False
            if k in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4):
                self.tool = k - pygame.K_0
            elif k == pygame.K_SPACE:
                self.paused = not self.paused
            elif k == pygame.K_PERIOD and self.paused:
                self.sim.step()
                self.after_step()
            elif k in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                self.speed_i = min(len(SPEEDS) - 1, self.speed_i + 1)
            elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
                self.speed_i = max(0, self.speed_i - 1)
            elif k == pygame.K_r:
                self.restart()
            elif k == pygame.K_s:
                if shift:
                    x, y, yaw = self.start
                    self.start = (x, y, ps.wrap(yaw - math.pi / 4))
                else:
                    mx, my = pygame.mouse.get_pos()
                    if mx < MAP_W:
                        self.start = (*self.s2w(mx, my), self.start[2])
                self.restart()
            elif k == pygame.K_TAB:
                self.load_scenario(self.scn_i + (-1 if shift else 1))
            elif k == pygame.K_BACKSPACE:
                self.obstacles.clear()
            elif k == pygame.K_c:
                self.waypoints = []
                self.restart()
            elif k == pygame.K_t:
                self.show_trail = not self.show_trail
            elif k == pygame.K_e:
                self.show_est = not self.show_est
            elif k == pygame.K_l:
                self.show_la = not self.show_la
            elif k == pygame.K_h:
                self.show_help = not self.show_help
            elif k == pygame.K_LEFTBRACKET:
                if self.tool == 3:
                    self.person_r = max(0.1, self.person_r - 0.05)
                else:
                    self.post_r = max(0.02, self.post_r - 0.02)
            elif k == pygame.K_RIGHTBRACKET:
                if self.tool == 3:
                    self.person_r = min(0.8, self.person_r + 0.05)
                else:
                    self.post_r = min(1.5, self.post_r + 0.02 if self.post_r < 0.2 else self.post_r + 0.1)
        if ev.type == pygame.MOUSEWHEEL:
            mx, my = pygame.mouse.get_pos()
            if mx < MAP_W:
                wx, wy = self.s2w(mx, my)
                self.scale = max(15.0, min(600.0, self.scale * (1.15 ** ev.y)))
                nx, ny = self.s2w(mx, my)
                self.cx += wx - nx
                self.cy += wy - ny
        if ev.type == pygame.MOUSEBUTTONDOWN:
            mx, my = ev.pos
            if mx >= MAP_W:
                if ev.button == 1:
                    for s, r, _ in self.slider_rects():
                        if r.inflate(16, 14).collidepoint(mx, my):
                            self.slider_drag = (s, r)
                            self.set_slider(s, r, mx)
                return True
            wx, wy = self.s2w(mx, my)
            if ev.button == 1:
                if self.tool == 1:
                    self.obstacles.append(ps.Circle(wx, wy, self.post_r))
                elif self.tool == 3:
                    self.obstacles.append(ps.Circle(wx, wy, self.person_r, vanish_after_wait=1.0))
                elif self.tool == 2:
                    self.drag_wall = (wx, wy)
                elif self.tool == 4:
                    self.waypoints.append((wx, wy))
                    self.sim.add_waypoint((wx, wy))
            elif ev.button == 2:
                self.pan = (mx, my, self.cx, self.cy)
            elif ev.button == 3:
                # pending waypoints first (not the current target)
                for i in range(len(self.sim.waypoints) - 1, self.sim.wi, -1):
                    px, py = self.sim.waypoints[i]
                    if math.hypot(px - wx, py - wy) < 0.25:
                        del self.sim.waypoints[i]
                        self.waypoints = list(self.sim.waypoints)
                        return True
                i = self.hit_obstacle(wx, wy)
                if i is not None:
                    del self.obstacles[i]
        if ev.type == pygame.MOUSEBUTTONUP:
            if ev.button == 1 and self.drag_wall:
                x1, y1 = self.drag_wall
                x2, y2 = self.s2w(*ev.pos)
                if math.hypot(x2 - x1, y2 - y1) > 0.1:
                    self.obstacles.append(ps.Wall(x1, y1, x2, y2))
                self.drag_wall = None
            if ev.button == 2:
                self.pan = None
            if ev.button == 1:
                self.slider_drag = None
        if ev.type == pygame.MOUSEMOTION:
            if self.pan:
                mx0, my0, cx0, cy0 = self.pan
                self.cx = cx0 - (ev.pos[0] - mx0) / self.scale
                self.cy = cy0 + (ev.pos[1] - my0) / self.scale
            if self.slider_drag:
                self.set_slider(*self.slider_drag, ev.pos[0])
        return True

    # ---------------------------------------------------------------- sim
    def after_step(self):
        s = self.sim
        if not self.trail or math.hypot(s.x - self.trail[-1][0], s.y - self.trail[-1][1]) > 0.01:
            self.trail.append((s.x, s.y, s.in_contact))
            e = s.est()
            self.etrail.append((e[0], e[1]))
        if not s.idle:
            ev = s.nav.events
            if len(ev) < self.seen_events:        # new leg -> new list
                self.seen_events = 0
            for e in ev[self.seen_events:]:
                self.events.append(f"{e[0]:6.1f}s  {e[3]}")
            self.seen_events = len(ev)

    def advance(self, real_dt):
        if self.paused:
            return
        self.acc += real_dt * SPEEDS[self.speed_i]
        n = 0
        prev_legs = len(self.sim.legs)
        while self.acc >= self.P.dt and n < 4000:
            self.sim.step()
            self.acc -= self.P.dt
            n += 1
            if len(self.sim.legs) != prev_legs:
                L = self.sim.legs[-1]
                for e in L.events[self.seen_events:]:
                    self.events.append(f"{e[0]:6.1f}s  {e[3]}")
                self.seen_events = 0
                self.events.append(f"{self.sim.t:6.1f}s  leg {len(self.sim.legs)} {L.outcome}"
                                   f" ({L.end_err * 100:.0f} cm)")
                prev_legs = len(self.sim.legs)
            self.after_step()
        if n >= 4000:
            self.acc = 0.0

    # ---------------------------------------------------------------- draw
    def text(self, s, pos, col=INK, font=None):
        surf = (font or self.f).render(s, True, col)
        self.screen.blit(surf, pos)
        return surf.get_width()

    def wedge(self, x, y, a, r, half, col, alpha):
        pts = [self.w2s(x, y)]
        for i in range(13):
            ang = a - half + 2 * half * i / 12
            pts.append(self.w2s(x + r * math.cos(ang), y + r * math.sin(ang)))
        surf = pygame.Surface((MAP_W, H), pygame.SRCALPHA)
        pygame.draw.polygon(surf, (*col, alpha), pts)
        self.screen.blit(surf, (0, 0))

    def draw_map(self):
        scr = self.screen
        scr.fill(BG, (0, 0, MAP_W, H))
        # grid
        x0, y1 = self.s2w(0, 0)
        x1, y0 = self.s2w(MAP_W, H)
        step = 0.5 if self.scale > 40 else 1.0
        gx = math.floor(x0 / step) * step
        while gx <= x1:
            c = GRID_M if abs(gx - round(gx)) < 1e-6 else GRID
            pygame.draw.line(scr, c, self.w2s(gx, y0), self.w2s(gx, y1))
            gx += step
        gy = math.floor(y0 / step) * step
        while gy <= y1:
            c = GRID_M if abs(gy - round(gy)) < 1e-6 else GRID
            pygame.draw.line(scr, c, self.w2s(x0, gy), self.w2s(x1, gy))
            gy += step
        # scale bar
        bx, by = 16, H - 20
        pygame.draw.line(scr, INK, (bx, by), (bx + int(self.scale), by), 2)
        self.text("1 m", (bx + int(self.scale) + 6, by - 7), MUTED, self.fs)

        s = self.sim
        P = self.P
        # legs
        pts = [self.start[:2]] + list(s.waypoints)
        for i in range(len(pts) - 1):
            col = (190, 190, 190) if i < s.wi else (150, 150, 150)
            a, b = self.w2s(*pts[i]), self.w2s(*pts[i + 1])
            n = max(1, int(math.dist(a, b) / 8))
            for j in range(0, n, 2):
                p0 = (a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n)
                p1 = (a[0] + (b[0] - a[0]) * (j + 1) / n, a[1] + (b[1] - a[1]) * (j + 1) / n)
                pygame.draw.line(scr, col, p0, p1, 1)
        # obstacles
        for o in self.obstacles:
            if isinstance(o, ps.Circle):
                r = max(2, int(o.r * self.scale))
                if not o.active(s.t):
                    pygame.draw.circle(scr, (200, 190, 170), self.w2s(o.x, o.y), r, 1)
                else:
                    col = PURPLE if o.vanish_after_wait else BROWN
                    pygame.draw.circle(scr, col, self.w2s(o.x, o.y), r)
            else:
                pygame.draw.line(scr, WALLC, self.w2s(o.x1, o.y1), self.w2s(o.x2, o.y2),
                                 max(3, int(0.04 * self.scale)))
        # waypoints
        for i, (wx, wy) in enumerate(s.waypoints):
            done = i < s.wi
            cur = i == s.wi and not s.idle
            c = (160, 190, 160) if done else GREEN
            pygame.draw.circle(scr, c, self.w2s(wx, wy), 7 if cur else 5)
            if cur:
                pygame.draw.circle(scr, GREEN, self.w2s(wx, wy), max(8, int(P.at_point * self.scale)), 1)
                pygame.draw.circle(scr, (170, 210, 170), self.w2s(wx, wy), int(P.near * self.scale), 1)
            self.text(str(i + 1), (self.w2s(wx, wy)[0] + 8, self.w2s(wx, wy)[1] - 16), c, self.fs)
        # start
        sx, sy, syaw = self.start
        pygame.draw.circle(scr, MUTED, self.w2s(sx, sy), 5, 1)
        pygame.draw.line(scr, MUTED, self.w2s(sx, sy),
                         self.w2s(sx + 0.3 * math.cos(syaw), sy + 0.3 * math.sin(syaw)), 1)
        # trails
        if self.show_est and len(self.etrail) > 1:
            pygame.draw.lines(scr, BLUE_L, False, [self.w2s(*p) for p in self.etrail], 1)
        if self.show_trail and len(self.trail) > 1:
            pygame.draw.lines(scr, BLUE, False, [self.w2s(p[0], p[1]) for p in self.trail], 2)
            for p in self.trail:
                if p[2]:
                    pygame.draw.circle(scr, RED, self.w2s(p[0], p[1]), 3)
        # look-ahead
        nav = s.nav
        ex, ey, eyaw = s.est()
        if self.show_la and not s.idle and nav.step in (31, 32) and nav.av == "NONE" \
                and hasattr(nav, "la_point"):
            lx, ly = nav.la_point
            pygame.draw.line(scr, (255, 112, 67), self.w2s(ex, ey), self.w2s(lx, ly), 1)
            pygame.draw.circle(scr, (255, 112, 67), self.w2s(lx, ly), 5, 2)
        # sensors
        half = math.radians(P.us_cone_deg)
        thr = {"F": P.front_block, "P": P.side_block, "S": P.side_block}
        for n, u in s.us.items():
            a = s.yaw + u.side * math.radians(P.side_mount_deg)
            px, py = ps.sensor_xy(P, s.x, s.y, s.yaw, u.side)
            v = u.filtered
            blocked = v is not None and v < thr[n]
            r = min(P.us_max, v) if v is not None else 1.2
            self.wedge(px, py, a, r, half, RED if blocked else (AMBER if v is not None else (180, 180, 180)),
                       70 if v is not None else 30)
            if n == "F":        # stop / clear-again distances
                for rr, col in ((P.front_block, RED), (P.front_clear, (240, 150, 150))):
                    pts = [self.w2s(px + rr * math.cos(a + d), py + rr * math.sin(a + d))
                           for d in (-half, -half / 2, 0, half / 2, half)]
                    pygame.draw.lines(scr, col, False, pts, 1)
        # robot body
        col = RED if s.in_contact else BLUE
        c = self.w2s(s.x, s.y)
        pygame.draw.circle(scr, (255, 255, 255), c, int(P.body_r * self.scale))
        pygame.draw.circle(scr, col, c, int(P.body_r * self.scale), 2)
        cy_, sy_ = math.cos(s.yaw), math.sin(s.yaw)
        for side in (1, -1):        # tracks
            ox, oy = -sy_ * side * P.track_width / 2, cy_ * side * P.track_width / 2
            a = self.w2s(s.x + ox - cy_ * 0.15, s.y + oy - sy_ * 0.15)
            b = self.w2s(s.x + ox + cy_ * 0.15, s.y + oy + sy_ * 0.15)
            pygame.draw.line(scr, (70, 70, 70), a, b, max(3, int(0.05 * self.scale)))
        pygame.draw.line(scr, col, c, self.w2s(s.x + P.body_r * cy_, s.y + P.body_r * sy_), 3)
        # estimate ghost
        pygame.draw.circle(scr, BLUE_L, self.w2s(ex, ey), 3)
        # wall being drawn / cursor preview
        mx, my = pygame.mouse.get_pos()
        if self.drag_wall:
            pygame.draw.line(scr, WALLC, self.w2s(*self.drag_wall), (mx, my), 3)
        elif mx < MAP_W and self.tool in (1, 3):
            r = self.post_r if self.tool == 1 else self.person_r
            pygame.draw.circle(scr, MUTED, (mx, my), max(2, int(r * self.scale)), 1)
        # header
        self.text(f"{self.scn_names[self.scn_i]}: {self.scn_desc}", (12, 10), INK, self.f)
        tool = TOOLS[self.tool]
        extra = f" r={self.post_r:.2f} m" if self.tool == 1 else (f" r={self.person_r:.2f} m" if self.tool == 3 else "")
        self.text(f"tool: {tool}{extra}   speed {SPEEDS[self.speed_i]:g}x"
                  + ("   PAUSED" if self.paused else ""), (12, 30), BLUE, self.f)
        if self.show_help:
            lines = ["L-click place   L-drag wall   R-click delete   wheel zoom   M-drag pan",
                     "1 post 2 wall 3 person 4 waypoint   [ ] size   space pause   . step   +/- speed",
                     "R restart   S start here (Shift+S rotate)   Tab scenario   Bksp clear obs   C clear pts",
                     "T trail   E estimate   L look-ahead   H help"]
            for i, l in enumerate(lines):
                self.text(l, (12, H - 98 + i * 17), MUTED, self.fs)

    def bar(self, x, y, w, label, val, thr_lo, thr_hi, rng):
        self.text(label, (x, y), INK)
        bx = x + 26
        pygame.draw.rect(self.screen, (236, 236, 236), (bx, y + 2, w, 12))
        if val is not None:
            f = min(1.0, val / rng)
            col = RED if val < thr_lo else AMBER if thr_hi is not None and val < thr_hi else GREEN
            pygame.draw.rect(self.screen, col, (bx, y + 2, int(w * f), 12))
        for t_ in (thr_lo, thr_hi):
            if t_ is not None:
                xx = bx + int(w * min(1.0, t_ / rng))
                pygame.draw.line(self.screen, INK, (xx, y), (xx, y + 15), 1)
        self.text("no echo" if val is None else f"{val * 1000:4.0f} mm", (bx + w + 8, y), MUTED, self.fs)

    def draw_panel(self):
        scr = self.screen
        x0 = MAP_W
        scr.fill(PANEL, (x0, 0, PANEL_W, H))
        pygame.draw.line(scr, GRID_M, (x0, 0), (x0, H))
        s, P = self.sim, self.P
        nav = s.nav
        x = x0 + 16
        y = 12
        self.text(f"t = {s.t:7.1f} s", (x, y), INK, self.fb)
        y += 30
        step = None if s.idle else ("BLOCKED" if nav.blocked else nav.step)
        self.text("step  " + STEP_NAMES.get(step, str(step)), (x, y), BLUE if step != "BLOCKED" else RED)
        y += 20
        av = "-" if s.idle else nav.av
        self.text(f"avoid {av}", (x, y), RED if av not in ("-", "NONE") else MUTED)
        if not s.idle and nav.av == "WAIT":
            self.text(f"{max(0.0, P.wait_s - (s.t - nav.t_wait)):.1f} s", (x + 130, y), RED)
        y += 26
        # sensors
        self.bar(x, y, 220, "F", s.us["F"].filtered, P.front_block, P.front_clear, 2.0); y += 20
        self.bar(x, y, 220, "P", s.us["P"].filtered, P.side_block, None, 2.0); y += 20
        self.bar(x, y, 220, "S", s.us["S"].filtered, P.side_block, None, 2.0); y += 26
        # tracks
        self.text(f"port  cmd {s.cmd[0]:+.3f}  act {s.vp:+.3f} m/s", (x, y), INK, self.fs); y += 17
        self.text(f"stbd  cmd {s.cmd[1]:+.3f}  act {s.vs:+.3f} m/s", (x, y), INK, self.fs); y += 22
        # leg
        if not s.idle:
            tx, ty = nav.tx, nav.ty
            d = math.hypot(tx - s.x, ty - s.y)
            xt = abs(nav.ux * (s.y - nav.sy) - nav.uy * (s.x - nav.sx))
            self.text(f"leg {s.wi + 1}/{len(s.waypoints)} -> ({tx:.1f}, {ty:.1f})  d {d:.2f} m",
                      (x, y), INK, self.fs); y += 17
            self.text(f"off line {xt * 100:.0f} cm (limit {P.max_off_line:.1f} m)   "
                      f"detours {nav.detours}/{P.max_detours}", (x, y), INK, self.fs); y += 17
            self.text(f"leg time {s.t - nav.t0:.0f} / {nav.time_limit:.0f} s", (x, y), INK, self.fs)
        y += 20
        clr = "-" if math.isinf(s.clearance) else f"{s.clearance:.2f} m"
        self.text(f"clearance {clr}   contacts {s.collisions}", (x, y),
                  RED if s.in_contact or s.collisions else INK, self.fs)
        y += 24
        self.text("events", (x, y), MUTED, self.fs); y += 16
        for e in list(self.events)[-6:]:
            self.text(e[:58], (x, y), INK, self.fs); y += 15
        y = max(y, 400) + 6
        self.text("legs", (x, y), MUTED, self.fs); y += 16
        for i, L in list(enumerate(s.legs))[-3:]:
            col = GREEN if L.outcome == "reached" else RED
            self.text(f"{i + 1}: {L.outcome} err {L.end_err * 100:.0f} cm  xt {L.max_xtrack * 100:.0f} cm"
                      f"  det {L.detours}  {L.duration:.0f} s", (x, y), col, self.fs); y += 15
        # sliders
        for sdef, r, yy in self.slider_rects():
            key, label, lo, hi, st, fmt = sdef
            v = getattr(P, key)
            self.text(label, (x, yy + 2), INK, self.fs)
            pygame.draw.rect(scr, (225, 225, 225), r, border_radius=4)
            u = (v - lo) / (hi - lo)
            kx = r.x + int(max(0, min(1, u)) * r.w)
            pygame.draw.rect(scr, BLUE_L, (r.x, r.y, kx - r.x, r.h), border_radius=4)
            pygame.draw.circle(scr, BLUE, (kx, r.centery), 7)
            self.text(fmt.format(v), (r.right + 12, yy + 2), MUTED, self.fs)
        self.text("parameters (drag)", (x, H - 22 * len(SLIDERS) - 30), MUTED, self.fs)

    # ---------------------------------------------------------------- loop
    def run(self):
        running = True
        while running:
            dt = self.clock.tick(60) / 1000.0
            for ev in pygame.event.get():
                if not self.handle(ev):
                    running = False
            self.advance(min(dt, 0.1))
            self.draw_map()
            self.draw_panel()
            pygame.display.flip()
        pygame.quit()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-s", "--scenario", default="course", choices=list(ps.scenarios()))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--snapshot", help=argparse.SUPPRESS)       # headless test: save PNG
    ap.add_argument("--sim-seconds", type=float, default=30, help=argparse.SUPPRESS)
    a = ap.parse_args()
    live = Live(a.scenario, a.seed)
    if a.snapshot:
        live.speed_i = SPEEDS.index(1)
        steps = int(a.sim_seconds / live.P.dt)
        for _ in range(steps):
            live.advance(live.P.dt)
        live.draw_map()
        live.draw_panel()
        pygame.image.save(live.screen, a.snapshot)
        pygame.quit()
        return
    live.run()


if __name__ == "__main__":
    main()