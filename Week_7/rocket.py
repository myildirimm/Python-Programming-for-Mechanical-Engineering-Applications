"""
Week 7 -> Week 8 bridge: the Rocket class from the lecture, drawn with Pygame.

Install once:   pip install pygame
Run:            python rocket_pygame.py

Keys:  SPACE = launch    R = reset    ESC = quit
"""
import pygame

# ---------------------------------------------------------------- settings
WIDTH, HEIGHT = 600, 800          # window size, pixels
GROUND_Y = HEIGHT - 60            # screen y of the ground, pixels
MAX_ALTITUDE = 9000.0             # altitude shown at the top of the window, m
SCALE = (GROUND_Y - 40) / MAX_ALTITUDE   # pixels per metre
FPS = 60
DT = 1 / FPS                      # simulation time step, s
SPEED = 5                         # physics steps per frame (5x faster than real time)

SKY, GROUND = (15, 30, 38), (61, 74, 82)
WHITE, TEAL, AMBER = (246, 244, 239), (79, 199, 194), (233, 184, 106)


# ---------------------------------------------------------------- the model
class Rocket:
    """Same physics as the lecture slide. Only draw() is new."""

    def __init__(self, m_dry, fuel, thrust, burn):
        self.m_dry, self.fuel = m_dry, fuel      # kg
        self.thrust, self.burn = thrust, burn    # N, kg/s
        self.y, self.v = 0.0, 0.0                # m, m/s

    def update(self, dt):
        mass = self.m_dry + self.fuel
        F = -mass * 9.81                         # weight
        if self.fuel > 0:                        # engine on
            F += self.thrust
            self.fuel -= self.burn * dt
        self.v += F / mass * dt
        self.y += self.v * dt

    def draw(self, screen):
        x = WIDTH // 2
        sy = GROUND_Y - self.y * SCALE           # metres -> screen pixels (y points down!)
        # body and nose
        pygame.draw.rect(screen, WHITE, (x - 8, sy - 40, 16, 40))
        pygame.draw.polygon(screen, TEAL, [(x - 8, sy - 40), (x + 8, sy - 40), (x, sy - 58)])
        # fins
        pygame.draw.polygon(screen, TEAL, [(x - 8, sy - 12), (x - 18, sy), (x - 8, sy)])
        pygame.draw.polygon(screen, TEAL, [(x + 8, sy - 12), (x + 18, sy), (x + 8, sy)])
        # flame while the engine is on
        if self.fuel > 0 and self.y > 0:
            pygame.draw.polygon(screen, AMBER, [(x - 6, sy), (x + 6, sy), (x, sy + 26)])


def new_rocket():
    return Rocket(m_dry=20, fuel=30, thrust=1500, burn=3)


# ---------------------------------------------------------------- the game loop
def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Rocket simulation")
    font = pygame.font.SysFont(None, 28)
    clock = pygame.time.Clock()

    rocket = new_rocket()
    launched, landed = False, False
    t, peak = 0.0, 0.0
    trail = []                                   # past positions, for the dotted path

    running = True
    while running:
        # 1) events: keyboard and window
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_SPACE and not launched:
                    launched = True
                elif event.key == pygame.K_r:
                    rocket = new_rocket()
                    launched, landed = False, False
                    t, peak, trail = 0.0, 0.0, []

        # 2) update: the same loop as in the lecture
        if launched and not landed:
            for _ in range(SPEED):
                rocket.update(DT)
                t += DT
                peak = max(peak, rocket.y)
                if rocket.y <= 0 and rocket.v < 0:   # back on the ground
                    rocket.y, rocket.v = 0.0, 0.0
                    landed = True
                    break
            trail.append(GROUND_Y - rocket.y * SCALE)

        # 3) draw: clear the screen, then draw everything again
        screen.fill(SKY)
        for km in range(1, int(MAX_ALTITUDE // 1000) + 1):       # altitude grid
            gy = GROUND_Y - km * 1000 * SCALE
            pygame.draw.line(screen, GROUND, (0, gy), (WIDTH, gy), 1)
            screen.blit(font.render(f"{km} km", True, GROUND), (8, gy - 22))
        pygame.draw.rect(screen, GROUND, (0, GROUND_Y, WIDTH, HEIGHT - GROUND_Y))
        for sy in trail[::4]:
            pygame.draw.circle(screen, TEAL, (WIDTH // 2 + 40, int(sy)), 2)
        rocket.draw(screen)

        lines = [
            f"t        = {t:6.1f} s",
            f"altitude = {rocket.y:6.0f} m",
            f"speed    = {rocket.v:6.0f} m/s",
            f"fuel     = {max(rocket.fuel, 0):6.1f} kg",
            f"peak     = {peak:6.0f} m",
        ]
        for i, text in enumerate(lines):
            screen.blit(font.render(text, True, WHITE), (WIDTH - 230, 16 + 26 * i))
        if not launched:
            msg = "SPACE = launch"
        elif landed:
            msg = "Landed.  R = reset"
        else:
            msg = "ENGINE ON" if rocket.fuel > 0 else "coasting"
        screen.blit(font.render(msg, True, AMBER), (16, HEIGHT - 40))

        pygame.display.flip()
        clock.tick(FPS)                          # wait so the loop runs at 60 frames per second

    pygame.quit()


if __name__ == "__main__":
    main()