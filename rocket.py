"""
Rocket (week 11): the trajectory, drag and the size of dt, live in Pygame.

A 0.5 kg model rocket leaves the launch rail at 80 degrees. The engine pushes 20 N for 1.5 s;
weight pulls down and air drag k*v^2 acts against the velocity.
    state      x, y, vx, vy
    decide     engine on while t < 1.5 s
    step(dt)   Newton with thrust, weight and drag, then the Euler update

Launch once with dt = 1 s (key 1) and once with dt = 0.01 s (key 4): which apogee do you trust?

Run:   python rocket.py       (one_loop.py must be in the same folder)
Keys:  SPACE = launch   UP / DOWN = launch angle   1 2 3 4 = dt of 1, 0.5, 0.1, 0.01 s
       P = pause   R = start again (forget the flights)   + / - = faster / slower   ESC = quit
"""
import math

import pygame

from one_loop import (Model, Simulation, text, font, PANEL_X, BG, GRID, DIM, WHITE, TEAL, AMBER, ORANGE)

ORIGIN = (70, 556)                 # the launch pad in the window (pixels)
SCALE = 2.6                        # pixels per metre
DT_KEYS = {pygame.K_1: 1.0, pygame.K_2: 0.5, pygame.K_3: 0.1, pygame.K_4: 0.01}


def to_screen(x, y):
    """Metres (y up) -> pixels (y down)."""
    return (ORIGIN[0] + x * SCALE, ORIGIN[1] - y * SCALE)


class Rocket(Model):
    name, title = "rocket", "Rocket"
    dt = 0.01
    keys = "SPACE = launch    UP / DOWN = angle    1 2 3 4 = dt"

    def __init__(self, angle_deg=80.0, m=0.5, thrust=20.0, burn_time=1.5, k_drag=0.0009):
        self.angle_deg = angle_deg         # launch angle for the next flight (degrees)
        self.m, self.thrust_n, self.burn_time, self.k, self.g = m, thrust, burn_time, k_drag, 9.81
        self.reset()

    def reset(self):
        """Back on the launch pad."""
        self.x, self.y, self.vx, self.vy = 0.0, 0.0, 0.0, 0.0
        self.engine_on, self.launched, self.landed = False, False, False
        self.flight_dt, self.flight_angle = self.dt, self.angle_deg

    def launch(self):
        self.reset()
        angle = math.radians(self.angle_deg)
        self.tx = self.thrust_n * math.cos(angle)        # thrust parts (N)
        self.ty = self.thrust_n * math.sin(angle)
        self.launched, self.engine_on = True, True       # the engine lights at t = 0

    # ---- the simulation
    def decide(self, t, dt):
        return t < self.burn_time                        # engine on for the first burn_time seconds

    def step(self, engine_on, dt):
        self.engine_on = engine_on
        v = math.hypot(self.vx, self.vy)                 # speed (m/s)
        fx = (self.tx if engine_on else 0.0) - self.k * v * self.vx
        fy = (self.ty if engine_on else 0.0) - self.k * v * self.vy - self.m * self.g
        self.vx += fx / self.m * dt
        self.vy += fy / self.m * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.y < 0 and self.vy < 0:                   # back on the ground
            self.y, self.landed = 0.0, True

    def finished(self):
        return not self.launched or self.landed          # waiting on the pad, or landed

    def state(self):
        return {"x": self.x, "y": self.y, "vx": self.vx, "vy": self.vy, "engine": int(self.engine_on),
                "angle": self.flight_angle, "dt": self.flight_dt}

    # ---- Pygame
    def on_event(self, event):
        if event.type != pygame.KEYDOWN:
            return False
        if event.key == pygame.K_SPACE and self.finished():
            self.launch()
            return True                                  # a new run: the clock starts at 0
        if event.key in DT_KEYS:
            self.dt = DT_KEYS[event.key]                 # used from the next launch on
        elif event.key == pygame.K_UP:
            self.angle_deg = min(self.angle_deg + 5, 90)
        elif event.key == pygame.K_DOWN:
            self.angle_deg = max(self.angle_deg - 5, 10)
        if not self.launched:
            self.flight_dt, self.flight_angle = self.dt, self.angle_deg
        return False

    def draw(self, screen, sim):
        # axes: every 50 m
        for k in range(0, 251, 50):
            x, y = to_screen(k, 0)
            if k:
                pygame.draw.line(screen, GRID, to_screen(0, k), to_screen(250, k))
                text(screen, f"{k}", (ORIGIN[0] - 8, to_screen(0, k)[1]), 18, DIM, anchor="midright")
            text(screen, f"{k} m" if k == 250 else f"{k}", (x, y + 6), 18, DIM, anchor="midtop")
        pygame.draw.line(screen, DIM, (40, ORIGIN[1]), (to_screen(250, 0)[0] + 10, ORIGIN[1]), 2)
        text(screen, "height (m)", (ORIGIN[0] + 10, 12), 18, DIM)

        # earlier flights, read from the stored tables; the newest is amber
        taken = []
        old = sim.runs[-4:]
        for n, rows in enumerate(old):
            color = AMBER if n == len(old) - 1 else (96, 116, 124)
            self.draw_flight(screen, rows, color, 2, taken)

        # this flight
        if self.launched and len(sim.rows) > 1:
            self.draw_flight(screen, sim.rows, TEAL, 3, taken, label=self.landed or self.vy < 0)

        # the launch rail, then the rocket
        a = math.radians(self.angle_deg if not self.launched or self.landed else self.flight_angle)
        rail_end = (ORIGIN[0] + 44 * math.cos(a), ORIGIN[1] - 44 * math.sin(a))
        pygame.draw.line(screen, DIM, ORIGIN, rail_end, 3)
        if self.launched and math.hypot(self.vx, self.vy) > 0.5 and not self.landed:
            a = math.atan2(self.vy, self.vx)
        self.draw_rocket(screen, to_screen(self.x, self.y), a)

        # what is happening
        if not self.launched:
            status, color = f"ON THE PAD: next flight {self.angle_deg:.0f}°, dt = {self.dt:g} s", AMBER
        elif self.landed:
            status, color = f"LANDED after {sim.t:.2f} s.  SPACE = launch again", WHITE
        else:
            status, color = ("ENGINE ON", AMBER) if self.engine_on else ("coasting", WHITE)
        text(screen, status, (PANEL_X - 24, 14), 20, color, anchor="topright")

    def draw_flight(self, screen, rows, color, width, taken, label=True):
        points = [to_screen(r["x"], r["y"]) for r in rows]
        pygame.draw.lines(screen, color, False, points, width)
        dt = rows[0]["dt"]
        if dt >= 0.1:                                    # coarse steps: one dot per step
            for p in points:
                pygame.draw.circle(screen, color, (round(p[0]), round(p[1])), 4)
        if label:                                        # the apogee, without covering another label
            top = max(rows, key=lambda r: r["y"])
            x, y = to_screen(top["x"], top["y"])
            words = f"dt = {dt:g} s: {top['y']:.0f} m"
            box = pygame.Rect((0, 0), font(20).size(words))
            box.midbottom = (round(x), round(y - 10))
            while any(box.colliderect(other) for other in taken):
                box.move_ip(0, -26)                      # move up until it is free
            taken.append(box)
            text(screen, words, box.midbottom, 20, color, anchor="midbottom", bg=BG)

    def draw_rocket(self, screen, pos, angle):
        c, s = math.cos(angle), -math.sin(angle)         # screen y points down

        def p(along, across):
            return (pos[0] + along * c - across * s, pos[1] + along * s + across * c)

        if self.launched and self.engine_on and not self.landed:
            pygame.draw.polygon(screen, AMBER, [p(-12, -4), p(-12, 4), p(-26, 0)])
        pygame.draw.polygon(screen, WHITE, [p(14, 0), p(6, -5), p(-12, -5), p(-12, 5), p(6, 5)])
        pygame.draw.polygon(screen, ORANGE, [p(-6, -5), p(-14, -10), p(-12, -5)])
        pygame.draw.polygon(screen, ORANGE, [p(-6, 5), p(-14, 10), p(-12, 5)])

    def panel(self, sim):
        v = math.hypot(self.vx, self.vy)
        flights = list(sim.runs) + ([sim.rows] if self.launched and len(sim.rows) > 1 else [])
        table = [("dt      apogee", DIM)]
        for rows in flights[-4:]:
            table.append(f"{rows[0]['dt']:<6g}{max(r['y'] for r in rows):7.1f} m")
        return [
            ("STATE", [f"x = {self.x:6.1f} m", f"y = {self.y:6.1f} m", f"v = {v:6.1f} m/s"]),
            ("DECIDE", [("engine ON", AMBER) if self.engine_on and not self.landed else "engine off"]),
            ("STEP(DT)", [f"dt = {self.flight_dt:g} s, {self.flight_angle:.0f}°"]),
            ("FLIGHTS", table),
        ]


if __name__ == "__main__":
    Simulation(Rocket()).run()
