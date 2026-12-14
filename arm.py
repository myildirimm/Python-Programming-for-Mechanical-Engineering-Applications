"""
Robot arm (week 9): kinematics and control, live in Pygame.

A two-link arm turns each joint towards the angles that put its hand on the target.
    state      joint angles q1 and q2
    decide     inverse kinematics gives the target angles; each joint turns at
               w = kp * (q_target - q), never faster than w_max
    step(dt)   q = q + w * dt; forward kinematics gives the hand position

Run:   python arm.py          (one_loop.py must be in the same folder)
Keys:  click = new target    P = pause   R = start again   + / - = faster / slower   ESC = quit
"""
import math

import numpy as np
import pygame

from one_loop import (Model, Simulation, text, signed, dashed_line, dashed_circle,
                      PANEL_X, BAR_Y, GRID, DIM, WHITE, TEAL, ORANGE)

L1, L2 = 1.0, 0.7                  # link lengths (m)
BASE = (330, 410)                  # where the base sits in the window (pixels)
SCALE = 165                        # pixels per metre


def forward_kinematics(q1, q2):
    """Joint angles (rad) -> elbow and hand positions (m)."""
    elbow = np.array([L1 * math.cos(q1), L1 * math.sin(q1)])
    hand = elbow + np.array([L2 * math.cos(q1 + q2), L2 * math.sin(q1 + q2)])
    return elbow, hand


def inverse_kinematics(x, y):
    """Hand target (m) -> joint angles (rad), the solution with q2 >= 0."""
    c2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError(f"target ({x:.2f}, {y:.2f}) is {math.hypot(x, y):.2f} m away: out of reach")
    q2 = math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return q1, q2


def to_screen(p):
    """Metres (y up) -> pixels (y down)."""
    return (BASE[0] + p[0] * SCALE, BASE[1] - p[1] * SCALE)


def to_world(pos):
    """Pixels -> metres."""
    return ((pos[0] - BASE[0]) / SCALE, (BASE[1] - pos[1]) / SCALE)


class RobotArm(Model):
    name, title = "arm", "Robot arm"
    dt = 0.02
    keys = "click = new target"

    def __init__(self, target=(0.6, 1.2), q_start=(-0.3, 0.4), kp=2.0, w_max=1.0):
        self.q_start = np.array(q_start, dtype=float)
        self.kp = kp                       # control gain (1/s)
        self.w_max = w_max                 # motor speed limit (rad/s)
        self.set_target(*target)
        self.reset()

    def reset(self):
        self.q = self.q_start.copy()       # joint angles (rad)
        self.w = np.zeros(2)               # joint speeds of the last step (rad/s)

    def set_target(self, x, y):
        self.q_target = np.array(inverse_kinematics(x, y))   # raises ValueError if out of reach
        self.target = (x, y)
        self.message, self.bad_click = "", None

    # ---- the simulation
    def decide(self, t, dt):
        w = self.kp * (self.q_target - self.q)                # P-control on both joints at once
        return np.clip(w, -self.w_max, self.w_max)            # no faster than the motors

    def step(self, w, dt):
        self.w = w
        self.q = self.q + w * dt                              # joints turn at speed w

    def state(self):
        elbow, hand = forward_kinematics(*self.q)
        return {"q1": float(self.q[0]), "q2": float(self.q[1]), "x": float(hand[0]), "y": float(hand[1]),
                "target_x": self.target[0], "target_y": self.target[1]}

    # ---- Pygame
    def on_event(self, event):
        if event.type == pygame.MOUSEBUTTONDOWN and event.pos[0] < PANEL_X and event.pos[1] < BAR_Y:
            x, y = to_world(event.pos)
            try:
                self.set_target(x, y)
            except ValueError as error:                       # week 3: catch the error, keep going
                self.message = f"ValueError: {error}"
                self.bad_click = (x, y)
        return False                                          # same run: the arm simply moves on

    def draw(self, screen, sim):
        # grid every 0.5 m
        for k in range(-4, 6):
            x = BASE[0] + k * 0.5 * SCALE
            if 0 <= x < PANEL_X:
                pygame.draw.line(screen, GRID, (x, 0), (x, BAR_Y))
            y = BASE[1] - k * 0.5 * SCALE
            if 0 <= y < BAR_Y:
                pygame.draw.line(screen, GRID, (0, y), (PANEL_X, y))
        text(screen, "grid: 0.5 m", (20, 16), 18, DIM)

        # the hand can reach the ring between the two dashed circles
        dashed_circle(screen, DIM, BASE, (L1 + L2) * SCALE)
        dashed_circle(screen, DIM, BASE, abs(L1 - L2) * SCALE)
        text(screen, f"reach {L1 + L2:.1f} m", (BASE[0], BASE[1] - (L1 + L2) * SCALE - 6), 18, DIM,
             anchor="midbottom")

        # the hand path since the target was set, read from the recorded rows
        rows = []
        for row in reversed(sim.rows[-1000:]):
            if (row["target_x"], row["target_y"]) != self.target:
                break
            rows.append(row)
        rows.reverse()
        every = max(1, round(0.5 / sim.dt))                   # a faint arm every 0.5 s
        for row in rows[::every]:
            elbow, hand = forward_kinematics(row["q1"], row["q2"])
            pygame.draw.lines(screen, (58, 86, 96), False, [BASE, to_screen(elbow), to_screen(hand)], 4)
        if len(rows) > 1:
            pygame.draw.lines(screen, TEAL, False, [to_screen((r["x"], r["y"])) for r in rows], 3)

        # the target
        tx, ty = to_screen(self.target)
        pygame.draw.line(screen, ORANGE, (tx - 10, ty - 10), (tx + 10, ty + 10), 4)
        pygame.draw.line(screen, ORANGE, (tx - 10, ty + 10), (tx + 10, ty - 10), 4)
        text(screen, "target", (tx - 14, ty - 12), 20, ORANGE, anchor="bottomright")

        # a click the arm cannot reach
        if self.bad_click:
            bx, by = to_screen(self.bad_click)
            dashed_line(screen, ORANGE, BASE, (bx, by), 2, 6)
            pygame.draw.circle(screen, ORANGE, (round(bx), round(by)), 9, 3)
            text(screen, f"{math.hypot(*self.bad_click):.2f} m", (bx + 14, by), 20, ORANGE, anchor="midleft")
            text(screen, self.message, (20, BAR_Y - 34), 20, ORANGE)

        # the arm
        elbow, hand = forward_kinematics(*self.q)
        e, h = to_screen(elbow), to_screen(hand)
        pygame.draw.rect(screen, (61, 74, 82), (BASE[0] - 36, BASE[1] + 8, 72, 20), border_radius=4)
        pygame.draw.line(screen, WHITE, BASE, e, 16)
        pygame.draw.line(screen, WHITE, e, h, 11)
        pygame.draw.circle(screen, (61, 74, 82), BASE, 15)
        pygame.draw.circle(screen, WHITE, BASE, 15, 3)
        pygame.draw.circle(screen, TEAL, (round(e[0]), round(e[1])), 11)
        pygame.draw.circle(screen, TEAL, (round(h[0]), round(h[1])), 8)

    def panel(self, sim):
        elbow, hand = forward_kinematics(*self.q)
        error_mm = 1000 * math.hypot(hand[0] - self.target[0], hand[1] - self.target[1])
        q1, q2 = np.degrees(self.q)
        a1, a2 = np.degrees(self.q_target)
        return [
            ("STATE", [f"q1 = {q1:6.1f}°", f"q2 = {q2:6.1f}°"]),
            ("DECIDE", [f"w1 = {signed(self.w[0])} rad/s", f"w2 = {signed(self.w[1])} rad/s"]),
            ("STEP(DT)", [f"hand x = {hand[0]:5.2f} m", f"hand y = {hand[1]:5.2f} m"]),
            ("TARGET", [f"({self.target[0]:.2f}, {self.target[1]:.2f}) m", f"q = {a1:.1f}°, {a2:.1f}°"]),
            ("ERROR", [(f"{error_mm:.1f} mm", TEAL if error_mm < 10 else WHITE)]),
        ]


if __name__ == "__main__":
    Simulation(RobotArm(target=(0.6, 1.2))).run()
