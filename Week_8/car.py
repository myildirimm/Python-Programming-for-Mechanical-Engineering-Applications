"""
Car (week 12): vehicle model and decision-making, live in Pygame.

A stopped car blocks our lane 80 m ahead.
    state      x, y, heading psi, speed v and the mode
    decide     a small state machine: cruise -> when the gap is under 40 m, change lane if the
               left lane is free, otherwise brake; then steering and braking controllers
    step(dt)   the kinematic bicycle model

Press B to block (or free) the left lane: the same rules give a different outcome.

Run:   python car.py          (one_loop.py must be in the same folder)
Keys:  B = block / free the left lane (starts again)   P = pause   R = start again   ESC = quit
"""
import math

import numpy as np
import pygame

from one_loop import (Model, Simulation, text, signed, dashed_line, PANEL_X, DIM, WHITE, TEAL, AMBER, ORANGE,
                      RED)

SCALE = 13                         # pixels per metre in the road view
ROAD_Y = 250                       # screen y of our lane's centre line (pixels)
BEHIND = 8                         # metres of road shown behind our car
STRIP_X, STRIP_SCALE = 24, 4.0     # the whole-road strip: left edge (pixels) and pixels per metre
STRIP_Y, STRIP_SCALE_Y = 471, 20   # ... and its y: our lane's centre line, pixels per metre (stretched)
ASPHALT, GRASS, CAR_GREY = (48, 58, 64), (24, 48, 42), (92, 100, 106)
MODE_COLOR = {"cruise": TEAL, "change lane": AMBER, "brake": ORANGE, "stopped": RED}


class Car(Model):
    name, title = "car", "Car"
    dt = 0.05
    keys = "B = block / free the left lane (starts again)"
    LANE_WIDTH = 3.5                                       # m
    ROAD_END = 180.0                                       # m

    def __init__(self, left_lane_free=True, v_cruise=15.0, obstacle_x=80.0, wheelbase=2.7):
        self.L, self.v_cruise = wheelbase, v_cruise
        self.obstacle_x, self.left_lane_free = obstacle_x, left_lane_free
        self.reset()

    def reset(self):
        self.x, self.y, self.psi, self.v = 0.0, 0.0, 0.0, self.v_cruise   # m, m, rad, m/s
        self.lane_y = 0.0                                  # centre line we steer to
        self.mode = "cruise"
        self.steer, self.accel = 0.0, 0.0                  # the last action

    def gap(self):
        """Distance to the stopped car, or infinity when it is not in our way."""
        in_our_lane = abs(self.y) < self.LANE_WIDTH / 2
        if in_our_lane and self.x < self.obstacle_x:
            return self.obstacle_x - self.x
        return math.inf

    # ---- the simulation
    def decide(self, t, dt):
        gap = self.gap()
        if self.mode == "cruise" and gap < 40:
            if self.left_lane_free:
                self.mode, self.lane_y = "change lane", self.LANE_WIDTH
            else:
                self.mode = "brake"
        if self.mode == "change lane" and abs(self.y - self.lane_y) < 0.1 and abs(self.psi) < 0.01:
            self.mode = "cruise"                                         # centred in the new lane

        steer = 0.012 * (self.lane_y - self.y) - 0.29 * self.psi        # back to the centre line
        steer = float(np.clip(steer, -0.3, 0.3))                        # steering limit (rad)
        if self.mode == "brake":
            need = self.v**2 / (2 * max(gap - 5.0, 0.5))                # stop 5 m behind it
            accel = -min(8.0, max(2.0, need))
        else:
            accel = float(np.clip(self.v_cruise - self.v, -3.0, 2.0))   # hold the cruise speed
        return steer, accel

    def step(self, action, dt):
        self.steer, self.accel = action
        self.x += self.v * math.cos(self.psi) * dt
        self.y += self.v * math.sin(self.psi) * dt
        self.psi += self.v / self.L * math.tan(self.steer) * dt
        self.v = max(0.0, self.v + self.accel * dt)
        if self.mode == "brake" and self.v == 0.0:
            self.mode = "stopped"

    def finished(self):
        return self.mode == "stopped" or self.x > self.ROAD_END

    def state(self):
        return {"x": self.x, "y": self.y, "psi": self.psi, "v": self.v, "mode": self.mode,
                "left_lane": "free" if self.left_lane_free else "blocked"}

    # ---- Pygame
    def on_event(self, event):
        if event.type == pygame.KEYDOWN and event.key == pygame.K_b:
            self.left_lane_free = not self.left_lane_free
            self.reset()
            return True                                    # a new run; the old path stays, faint
        return False

    def draw(self, screen, sim):
        cam = self.x - BEHIND

        def road(x, y):                                    # metres -> pixels, road view
            return (20 + (x - cam) * SCALE, ROAD_Y - y * SCALE)

        # grass, asphalt, edge lines, dashed centre line, distance posts
        top, bottom = road(0, 5.25)[1], road(0, -1.75)[1]
        pygame.draw.rect(screen, GRASS, (0, top - 36, PANEL_X, bottom - top + 72))
        pygame.draw.rect(screen, ASPHALT, (0, top, PANEL_X, bottom - top))
        for y in (top, bottom):
            pygame.draw.line(screen, WHITE, (0, y), (PANEL_X, y), 2)
        first = 8 * math.floor(cam / 8)
        for k in range(12):
            a, b = road(first + 8 * k, 1.75), road(first + 8 * k + 3, 1.75)
            pygame.draw.line(screen, WHITE, a, b, 2)
        for d in range(0, 201, 20):
            px = road(d, 0)[0]
            if 30 <= px < PANEL_X - 30 and d != self.obstacle_x:
                pygame.draw.line(screen, DIM, (px, bottom + 2), (px, bottom + 10), 2)
                text(screen, f"{d} m", (px, bottom + 12), 16, DIM, anchor="midtop")

        # the stopped car (hazard lights blink), and the car that blocks the left lane
        blink = (pygame.time.get_ticks() // 400) % 2 == 0
        self.draw_box(screen, road, self.obstacle_x + 4.5, 0.0, 0.0, CAR_GREY,
                      lights=AMBER if blink else None)
        text(screen, f"stopped car ({self.obstacle_x:.0f} m)", (road(self.obstacle_x + 2.25, 0)[0], bottom + 10),
             18, WHITE, anchor="midtop")
        if not self.left_lane_free:
            self.draw_box(screen, road, self.obstacle_x + 2.5, self.LANE_WIDTH, 0.0, CAR_GREY)
            text(screen, "left lane blocked", (road(self.obstacle_x + 0.25, 0)[0], top - 6), 18, WHITE,
                 anchor="midbottom")

        # what the car sees: the gap to the stopped car
        gap = self.gap()
        if gap < math.inf:
            a, b = road(self.x, self.y), road(self.obstacle_x, self.y)
            color = ORANGE if gap < 40 else DIM
            dashed_line(screen, color, a, b, 2, 6)
            text(screen, f"gap {gap:.1f} m", ((a[0] + b[0]) / 2, a[1] - 16), 18, color, anchor="midbottom",
                 bg=ASPHALT)

        # our car: its front is at (x, y)
        braking = self.mode in ("brake", "stopped")
        self.draw_box(screen, road, self.x, self.y, self.psi, TEAL, lights=RED if braking else None)

        # mode, big
        word = "PASSED" if self.x > self.ROAD_END else self.mode.upper()
        text(screen, word, (24, 16), 34, MODE_COLOR.get(self.mode, TEAL))
        text(screen, "left lane free" if self.left_lane_free else "left lane blocked", (26, 60), 20, DIM)

        self.draw_strip(screen, sim)

    def draw_box(self, screen, road, x, y, psi, color, lights=None):
        """A car 4.5 m x 1.8 m whose front is at (x, y), heading psi."""
        hx, hy = math.cos(psi), math.sin(psi)              # along the car
        nx, ny = -hy, hx                                   # across the car

        def corner(back, side):
            return road(x - back * hx + side * nx, y - back * hy + side * ny)

        pygame.draw.polygon(screen, color, [corner(0, 0.9), corner(0, -0.9), corner(4.5, -0.9), corner(4.5, 0.9)])
        pygame.draw.polygon(screen, (20, 36, 44), [corner(1.1, 0.75), corner(1.1, -0.75), corner(1.8, -0.75),
                                                   corner(1.8, 0.75)])
        if lights:
            for side in (0.55, -0.55):
                pygame.draw.circle(screen, lights, [round(v) for v in corner(4.35, side)], 4)

    def draw_strip(self, screen, sim):
        """The whole road from 0 to 180 m, with this run's path and the earlier ones."""
        def strip(x, y):
            return (STRIP_X + x * STRIP_SCALE, STRIP_Y - y * STRIP_SCALE_Y)

        text(screen, "the whole road, 0 to 180 m (y stretched)", (24, 336), 18, DIM)
        (x0, top), (x1, bottom) = strip(0, 5.25), strip(self.ROAD_END, -1.75)
        pygame.draw.rect(screen, ASPHALT, (x0, top, x1 - x0, bottom - top))
        dashed_line(screen, DIM, strip(0, 1.75), strip(self.ROAD_END, 1.75), 1, 8)
        for x, y in [(self.obstacle_x, 0.0)] + ([] if self.left_lane_free else [(self.obstacle_x - 2, self.LANE_WIDTH)]):
            (ax, ay), (bx, by) = strip(x, y + 0.9), strip(x + 4.5, y - 0.9)
            pygame.draw.rect(screen, CAR_GREY, (ax, ay, bx - ax, by - ay))
        text(screen, "0 m", (x0, bottom + 6), 16, DIM, anchor="topleft")
        text(screen, f"{self.ROAD_END:.0f} m", (x1, bottom + 6), 16, DIM, anchor="topright")

        labelled = set()
        old = sim.runs[-2:]
        runs = [(rows, AMBER if n == len(old) - 1 else (96, 116, 124), 2) for n, rows in enumerate(old)]
        runs.append((sim.rows, TEAL, 3))
        for rows, color, width in reversed(runs):          # newest first, so it gets the label
            if len(rows) > 1:
                pygame.draw.lines(screen, color, False, [strip(r["x"], r["y"]) for r in rows], width)
            last = rows[-1]
            done = last["mode"] == "stopped" or last["x"] > self.ROAD_END
            if done and last["mode"] not in labelled:
                labelled.add(last["mode"])
                if last["mode"] == "stopped":
                    words = f"left lane blocked: stops {self.obstacle_x - last['x']:.1f} m behind"
                    text(screen, words, (strip(last["x"], 0)[0], bottom + 6), 18, color, anchor="midtop")
                else:
                    text(screen, "left lane free: changes lane, passes", (x1, top - 4), 18, color,
                         anchor="bottomright")
        pygame.draw.circle(screen, TEAL, [round(v) for v in strip(self.x, self.y)], 5)

    def panel(self, sim):
        gap = self.gap()
        return [
            ("STATE", [f"x = {self.x:6.1f} m", f"y = {signed(self.y):>6} m",
                       f"heading {signed(math.degrees(self.psi), 1):>6}°", f"v = {self.v:6.1f} m/s"]),
            ("DECIDE", [(self.mode.upper(), MODE_COLOR[self.mode]),
                        f"gap = {gap:6.1f} m" if gap < math.inf else "gap: lane clear",
                        f"steer {signed(math.degrees(self.steer), 1):>6}°",
                        f"a = {signed(self.accel, 1):>6} m/s²"]),
            ("STEP(DT)", ["kinematic bicycle", f"dt = {self.dt:g} s"]),
        ]


if __name__ == "__main__":
    Simulation(Car()).run()
