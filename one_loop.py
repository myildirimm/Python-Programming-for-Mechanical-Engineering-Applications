"""
Course review: one loop, every machine (Pygame edition)

STUDENT COPY: fill in TODO 1-3 in Simulation.run() below. Until then nothing moves,
in any of the four windows. Then run arm.py, drone.py, rocket.py and car.py.

arm.py, drone.py, rocket.py and car.py each describe one machine as a class with the
same methods. Simulation.run() below calls those methods in the same order for every machine:

    state -> decide -> step(dt) -> record        then Pygame draws the new state

Install once:   pip install pygame-ce numpy
Run a machine:  python arm.py      (or drone.py, rocket.py, car.py; keep this file next to them)

Keys in every window:  P = pause   R = start again   + / - = faster / slower   ESC = quit
When you close the window, every run is saved to a CSV file: arm_runs.csv, drone_runs.csv, ...
"""
import csv
import math
import os

import pygame

# ---------------------------------------------------------------- window and colours
WIDTH, HEIGHT = 1120, 630      # pixels; fits on a 1366 x 768 laptop screen
FPS = 60                       # frames per second
PANEL_X = 770                  # the panel on the right starts here
BAR_Y = HEIGHT - 36            # the key bar at the bottom starts here

BG = (15, 30, 38)              # the dark background of the week 8 demos
PANEL = (25, 45, 55)
GRID = (34, 55, 65)
DIM = (120, 142, 150)          # axes, labels, dashed lines
WHITE = (246, 244, 239)
TEAL = (79, 199, 194)
AMBER = (233, 184, 106)
ORANGE = (240, 128, 60)
RED = (226, 88, 72)


# ---------------------------------------------------------------- the machines
class Model:
    """Every machine inherits from this class and fills in the methods."""

    name = "machine"           # short name: the runs are saved to <name>_runs.csv
    title = "Machine"          # shown in the window
    dt = 0.02                  # time step of the physics (s)
    speed = 1.0                # 1 = real time, 2 = twice as fast
    keys = ""                  # the machine's own keys, shown at the bottom of the window

    # ---- the simulation: the same four methods as always
    def state(self):
        raise NotImplementedError        # dictionary of numbers to record

    def decide(self, t, dt):
        return None                      # no controller: no action

    def step(self, action, dt):
        raise NotImplementedError        # move the machine dt seconds forward

    def finished(self):
        return False                     # True stops the clock (landed, stopped)

    # ---- new for Pygame
    def reset(self):
        pass                             # back to the start; the settings stay

    def on_event(self, event):
        return False                     # keys and mouse; return True to start a new run

    def draw(self, screen, sim):
        pass                             # paint the machine; sim.rows holds this run's table

    def panel(self, sim):
        return []                        # [(label, [line, ...]), ...] for the panel on the right


# ---------------------------------------------------------------- the loop, written once
class Simulation:
    """Runs one machine: state -> decide -> step(dt) -> record, then draws it with Pygame."""

    def __init__(self, model):
        self.model = model
        self.speed = model.speed         # 1 = real time
        self.runs = []                   # the tables of earlier runs
        self.rows = []                   # the table of this run: one row per step
        self.running, self.paused = True, False
        self.restart()

    def restart(self):
        """A new run: the clock goes back to 0; the old rows are kept in self.runs."""
        if len(self.rows) > 1:
            self.runs.append(self.rows)
        self.rows = []
        self.t = 0.0
        self.dt = self.model.dt          # the time step belongs to the machine
        self.budget = 0.0                # simulated seconds that are due but not done yet
        self.waited = 0.0                # for the "nothing moves" hint
        self.record()

    def record(self):
        """One row of the table: t and the machine's state."""
        row = {"t": round(self.t, 6)}    # round: 0.1 + 0.2 gives 0.30000000000000004
        row.update(self.model.state())
        self.rows.append(row)

    def run(self):
        pygame.init()
        screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption(f"{self.model.title}: one loop, every machine")
        clock = pygame.time.Clock()
        while self.running:
            self.handle_events()                         # keys, mouse, close button
            self.add_time(clock)                         # how many seconds are due?
            model, dt = self.model, self.dt
            while self.budget >= dt and not model.finished():
                # TODO 1 (decide): call the model's decide() method with self.t and dt; keep its answer as action
                # TODO 2 (step):   call the model's step() method with that action and dt
                # TODO 3 (record): add dt to self.t, then call self.record()
                self.budget -= dt
            self.draw(screen)                            # draw the new state ...
            pygame.display.flip()                        # ... and show it
        pygame.quit()
        self.save()

    def add_time(self, clock):
        """Turn the real time since the last frame into simulated seconds that are due."""
        real = min(clock.tick(FPS) / 1000, 0.1)          # s; never more than 0.1 s at once
        if not self.paused and not self.model.finished():
            self.budget += real * self.speed
            self.waited += real * self.speed

    def handle_events(self):
        for event in pygame.event.get():
            key = event.key if event.type == pygame.KEYDOWN else None
            char = getattr(event, "unicode", "") if key is not None else ""
            if event.type == pygame.QUIT or key == pygame.K_ESCAPE:
                self.running = False
            elif key == pygame.K_p:
                self.paused = not self.paused
            elif key == pygame.K_r:
                self.model.reset()                       # the machine back to its start
                self.runs, self.rows = [], []            # forget the earlier runs
                self.restart()
            elif char in ("+", "=") or key == pygame.K_KP_PLUS:
                self.speed = min(self.speed * 2, 16)
            elif char == "-" or key == pygame.K_KP_MINUS:
                self.speed = max(self.speed / 2, 1 / 8)
            elif self.model.on_event(event):             # the machine's own keys and mouse
                self.restart()                           # True: start a new run

    # ------------------------------------------------------------ drawing
    def draw(self, screen):
        screen.fill(BG)
        self.model.draw(screen, self)                    # the machine and its world
        self.draw_panel(screen)
        self.draw_bar(screen)
        if self.t == 0 and self.waited > 2 * self.dt:    # time is due, but the clock stands still
            box = pygame.Rect(20, BAR_Y - 52, PANEL_X - 40, 40)
            pygame.draw.rect(screen, PANEL, box, border_radius=8)
            text(screen, "Nothing moves? Fill in TODO 1-3 in one_loop.py", box.center, 22, ORANGE,
                 anchor="center")

    def draw_panel(self, screen):
        pygame.draw.rect(screen, PANEL, (PANEL_X, 0, WIDTH - PANEL_X, BAR_Y))
        x = PANEL_X + 24
        text(screen, self.model.title, (x, 16), 28, WHITE)
        if self.paused:
            text(screen, "PAUSED", (WIDTH - 24, 22), 22, AMBER, mono=True, anchor="topright")
        else:
            text(screen, f"t = {self.t:.2f} s", (WIDTH - 24, 22), 22, TEAL, mono=True, anchor="topright")
        y = 72
        for label, lines in self.model.panel(self):
            text(screen, label, (x, y), 18, TEAL, mono=True)
            y += 26
            for line in lines:
                words, color = line if isinstance(line, tuple) else (line, WHITE)
                text(screen, words, (x, y), 22, color, mono=True)
                y += 29
            y += 14

    def draw_bar(self, screen):
        pygame.draw.rect(screen, (10, 22, 28), (0, BAR_Y, WIDTH, HEIGHT - BAR_Y))
        text(screen, self.model.keys, (20, BAR_Y + 18), 18, WHITE, anchor="midleft")
        text(screen, f"P pause   R start again   +/- speed (x{self.speed:g})   ESC quit",
             (WIDTH - 20, BAR_Y + 18), 18, DIM, anchor="midright")

    # ------------------------------------------------------------ files (week 6)
    def save(self):
        """Every run, one row per step, saved as <name>_runs.csv."""
        runs = self.runs + ([self.rows] if len(self.rows) > 1 else [])
        if not runs:
            return
        file_name = f"{self.model.name}_runs.csv"
        columns = ["run"] + list(runs[0][0])
        try:
            with open(file_name, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
                writer.writeheader()
                for number, rows in enumerate(runs, start=1):
                    for row in rows:
                        writer.writerow({"run": number, **row})
        except OSError as error:
            print("Could not save the runs:", error)
            return
        print(f"Saved {len(runs)} run(s), {sum(len(r) for r in runs)} rows, to {os.path.abspath(file_name)}")


# ---------------------------------------------------------------- drawing helpers
_fonts = {}


def font(size, mono=False):
    """A Pygame font, made once and then reused."""
    if (size, mono) not in _fonts:
        names = ("consolas,menlo,dejavusansmono,liberationmono,couriernew" if mono
                 else "segoeui,helveticaneue,arial,dejavusans,liberationsans")
        _fonts[size, mono] = pygame.font.SysFont(names, size)
    return _fonts[size, mono]


def text(screen, words, pos, size=22, color=WHITE, mono=False, anchor="topleft", bg=None):
    """Write words on the screen. anchor: which point of the text sits at pos; bg: a box behind it."""
    image = font(size, mono).render(words, True, color)
    rect = image.get_rect(**{anchor: (round(pos[0]), round(pos[1]))})
    if bg:
        pygame.draw.rect(screen, bg, rect.inflate(10, 4), border_radius=4)
    screen.blit(image, rect)
    return rect


def signed(value, digits=2):
    """A number with its sign, as text; never shows -0.00."""
    return f"{round(value, digits) + 0.0:+.{digits}f}"


def dashed_line(screen, color, start, end, width=2, dash=10):
    """A dashed straight line from start to end (pixels)."""
    (x1, y1), (x2, y2) = start, end
    length = math.hypot(x2 - x1, y2 - y1)
    if length < 1:
        return
    for a in range(0, int(length), 2 * dash):
        b = min(a + dash, length)
        pygame.draw.line(screen, color,
                         (x1 + (x2 - x1) * a / length, y1 + (y2 - y1) * a / length),
                         (x1 + (x2 - x1) * b / length, y1 + (y2 - y1) * b / length), width)


def dashed_circle(screen, color, center, radius, width=2, dashes=90):
    """A dashed circle: every other short arc is drawn."""
    for k in range(0, dashes, 2):
        a, b = 2 * math.pi * k / dashes, 2 * math.pi * (k + 1) / dashes
        pygame.draw.line(screen, color,
                         (center[0] + radius * math.cos(a), center[1] - radius * math.sin(a)),
                         (center[0] + radius * math.cos(b), center[1] - radius * math.sin(b)), width)


def arrow(screen, color, start, end, width=3, head=10):
    """A straight arrow from start to end (pixels)."""
    pygame.draw.line(screen, color, start, end, width)
    angle = math.atan2(end[1] - start[1], end[0] - start[0])
    left = (end[0] - head * math.cos(angle - 0.45), end[1] - head * math.sin(angle - 0.45))
    right = (end[0] - head * math.cos(angle + 0.45), end[1] - head * math.sin(angle + 0.45))
    pygame.draw.polygon(screen, color, [end, left, right])


if __name__ == "__main__":
    print("This file holds the loop. Run a machine instead: python arm.py (or drone.py, rocket.py, car.py)")
