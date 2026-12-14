"""
Drone (week 10): holding a height with PID, live in Pygame.

    state      height z and vertical speed v
    decide     PID: T = m_guess*g + kp*e + ki*(sum of e*dt) - kd*v,   e = z_target - z
    step(dt)   Newton: m*a = T - m*g - c*v, then v and z (semi-implicit Euler)

The controller thinks the drone weighs 1.0 kg; it really weighs 1.2 kg.
Press I to switch the I term off and on, and watch the height.

Run:   python drone.py        (one_loop.py must be in the same folder)
Keys:  I = I term on/off   UP / DOWN = target height   P = pause   R = start again   ESC = quit
"""
import pygame

from one_loop import (Model, Simulation, text, signed, dashed_line, arrow,
                      BAR_Y, GRID, DIM, WHITE, TEAL, AMBER, ORANGE)

GROUND_Y = 556                     # screen y of the ground (pixels)
Z_MAX = 15.0                       # height at the top of the window (m)
SCALE = (GROUND_Y - 40) / Z_MAX    # pixels per metre
DRONE_X = 190                      # where the drone flies (pixels)
CHART = (340, 740)                 # left and right edge of the height chart (pixels)
WINDOW = 40.0                      # the chart shows the last 40 s


def zy(z):
    """Height (m) -> screen y (pixels)."""
    return GROUND_Y - z * SCALE


class Drone(Model):
    name, title = "drone", "Drone"
    dt, speed = 0.02, 2.0
    keys = "I = I term on/off    UP / DOWN = target height"

    def __init__(self, z_target=10.0, m=1.2, m_guess=1.0, c=0.4, kp=1.5, ki=0.3, kd=2.0, thrust_max=30.0):
        self.z_target, self.m, self.m_guess, self.c, self.g = z_target, m, m_guess, c, 9.81
        self.kp, self.ki, self.kd, self.thrust_max = kp, ki, kd, thrust_max
        self.i_on = True
        self.reset()

    def reset(self):
        self.z, self.vz = 0.0, 0.0         # height (m), vertical speed (m/s)
        self.thrust, self.a = 0.0, 0.0     # last thrust (N) and acceleration (m/s2)
        self.error_sum = 0.0               # the I term remembers past errors

    # ---- the simulation
    def decide(self, t, dt):
        error = self.z_target - self.z
        if self.i_on:
            self.error_sum += error * dt
        thrust = (self.m_guess * self.g                               # hover thrust, guessed mass
                  + self.kp * error                                   # P: push towards the target
                  + (self.ki * self.error_sum if self.i_on else 0.0)  # I: remove an error that stays
                  - self.kd * self.vz)                                # D: brake when climbing fast
        return min(max(thrust, 0.0), self.thrust_max)                 # motors give 0 .. thrust_max N

    def step(self, thrust, dt):
        self.thrust = thrust
        self.a = (thrust - self.m * self.g - self.c * self.vz) / self.m   # Newton: m a = T - m g - c v
        self.vz += self.a * dt                                            # speed first ...
        self.z += self.vz * dt                                            # ... then height
        if self.z < 0:                                                    # the ground stops the drone
            self.z, self.vz = 0.0, 0.0

    def state(self):
        return {"z": self.z, "vz": self.vz, "thrust": self.thrust,
                "z_target": self.z_target, "i_on": int(self.i_on)}

    # ---- Pygame
    def on_event(self, event):
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_i:
                self.i_on = not self.i_on
                self.error_sum = 0.0                      # the I term starts adding up from zero
            elif event.key == pygame.K_UP:
                self.z_target = min(self.z_target + 1, 14)
            elif event.key == pygame.K_DOWN:
                self.z_target = max(self.z_target - 1, 1)
        return False                                      # same run: the drone flies on

    def draw(self, screen, sim):
        x0, x1 = CHART
        t0 = max(0.0, sim.t - WINDOW)

        def tx(t):
            return x0 + (t - t0) / WINDOW * (x1 - x0)

        # height scale, shared by the drone and the chart
        for z in range(5, 16, 5):
            pygame.draw.line(screen, GRID, (72, zy(z)), (x1, zy(z)))
            text(screen, f"{z} m", (64, zy(z)), 18, DIM, anchor="midright")
        pygame.draw.rect(screen, (44, 58, 62), (20, GROUND_Y, 290, BAR_Y - GROUND_Y))
        pygame.draw.line(screen, DIM, (20, GROUND_Y), (310, GROUND_Y), 2)
        text(screen, "ground", (30, GROUND_Y + 8), 18, DIM)

        # the chart: shaded where the I term was off, then the height curve
        rows = [r for r in sim.rows[-int(WINDOW / sim.dt) - 2:] if r["t"] >= t0]
        start = None
        for r in rows + [{"t": sim.t, "i_on": 1}]:
            if not r["i_on"] and start is None:
                start = r["t"]
            elif r["i_on"] and start is not None:
                pygame.draw.rect(screen, (33, 54, 64), (tx(start), 40, tx(r["t"]) - tx(start), GROUND_Y - 40))
                text(screen, "I term off", (tx(start) + 8, 46), 18, DIM)
                start = None
        pygame.draw.line(screen, DIM, (x0, GROUND_Y), (x1, GROUND_Y), 2)
        pygame.draw.line(screen, DIM, (x0, 40), (x0, GROUND_Y), 2)
        for k in range(0, int(WINDOW) + 1, 10):
            text(screen, f"{t0 + k:.0f} s", (tx(t0 + k), GROUND_Y + 6), 18, DIM, anchor="midtop")
        text(screen, f"height over the last {WINDOW:.0f} s", (x0, 14), 18, DIM)
        if len(rows) > 1:
            pygame.draw.lines(screen, TEAL, False, [(tx(r["t"]), zy(r["z"])) for r in rows], 3)
        text(screen, f"{self.z:.2f} m", (tx(sim.t) - 6, zy(self.z) + 8), 20, WHITE, anchor="topright")

        # the target line, across the drone and the chart
        dashed_line(screen, ORANGE, (72, zy(self.z_target)), (x1, zy(self.z_target)), 2)
        text(screen, f"target {self.z_target:.0f} m", (x1, zy(self.z_target) - 4), 20, ORANGE,
             anchor="bottomright")

        # the drone: body, arms, rotors, legs; thrust up and weight down
        y = zy(self.z)
        body = pygame.Rect(0, 0, 60, 16)
        body.midbottom = (DRONE_X, round(y) - 10)
        for side in (-1, 1):
            pygame.draw.line(screen, WHITE, (DRONE_X + side * 20, body.top + 4), (DRONE_X + side * 54, body.top - 4), 4)
            pygame.draw.ellipse(screen, TEAL if self.thrust > 0 else DIM,
                                (DRONE_X + side * 54 - 23, body.top - 12, 46, 8))
            pygame.draw.line(screen, WHITE, (DRONE_X + side * 16, body.bottom), (DRONE_X + side * 24, y), 3)
        pygame.draw.rect(screen, WHITE, body, border_radius=5)
        arrow(screen, TEAL, (DRONE_X, body.top - 6), (DRONE_X, body.top - 6 - 3 * self.thrust))
        arrow(screen, ORANGE, (DRONE_X + 44, body.centery), (DRONE_X + 44, body.centery + 3 * self.m * self.g))
        text(screen, "T", (DRONE_X + 10, body.top - 30), 20, TEAL, anchor="midleft")
        text(screen, "mg", (DRONE_X + 52, body.centery + 4), 20, ORANGE, anchor="midleft")

    def panel(self, sim):
        return [
            ("STATE", [f"z = {self.z:6.2f} m", f"v = {signed(self.vz):>6} m/s"]),
            ("DECIDE (PID)", [f"T = {self.thrust:6.2f} N",
                              ("I term ON", TEAL) if self.i_on else ("I term OFF", AMBER)]),
            ("STEP(DT)", [f"a = {signed(self.a):>6} m/s²"]),
            ("SETTINGS", [f"target {self.z_target:.1f} m", f"mass {self.m} kg", f"guess {self.m_guess} kg"]),
        ]


if __name__ == "__main__":
    Simulation(Drone()).run()
