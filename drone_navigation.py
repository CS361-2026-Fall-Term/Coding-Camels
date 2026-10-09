import math
import random
import sys
import pygame

pygame.init()

# Screen settings
WIDTH, HEIGHT = 800, 600
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Drone Autonomous Search")

# Colors
WHITE = (240, 240, 240)
BLUE = (0, 120, 255)
RED = (220, 50, 50)
GRAY = (120, 120, 120)
GREEN = (40, 170, 70)
BLACK = (40, 40, 40)
YELLOW = (255, 200, 0)

clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 25)

# Settings
DRONE_START = (70, 300)
DRONE_RADIUS = 12
DRONE_SPEED = 2.0
TARGET_RADIUS = 12
OBSTACLE_COUNT = 6
MARGIN = 35


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_in_obstacles(point, obstacles, padding=0):
    for obstacle in obstacles:
        expanded = obstacle.inflate(padding * 2, padding * 2)
        if expanded.collidepoint(int(point[0]), int(point[1])):
            return True
    return False


def line_blocked(start, end, obstacles, padding=0):
    """Check whether a straight line intersects any obstacle."""
    for obstacle in obstacles:
        expanded = obstacle.inflate(padding * 2, padding * 2)
        if expanded.clipline(
            (round(start[0]), round(start[1])),
            (round(end[0]), round(end[1]))
        ):
            return True
    return False


def generate_obstacles():
    """Generate random rectangular obstacles."""
    obstacles = []
    attempts = 0

    while len(obstacles) < OBSTACLE_COUNT and attempts < 1000:
        attempts += 1

        width = random.randint(45, 100)
        height = random.randint(45, 110)
        x = random.randint(160, WIDTH - width - MARGIN)
        y = random.randint(MARGIN, HEIGHT - height - MARGIN)

        candidate = pygame.Rect(x, y, width, height)

        # Keep the drone's starting area clear.
        if candidate.inflate(100, 100).collidepoint(*DRONE_START):
            continue

        # Keep obstacles separated from each other.
        if any(candidate.inflate(25, 25).colliderect(o)
               for o in obstacles):
            continue

        obstacles.append(candidate)

    return obstacles


def generate_target(obstacles):
    """Choose a random target location."""
    for _ in range(2000):
        point = (
            random.randint(WIDTH // 2, WIDTH - MARGIN),
            random.randint(MARGIN, HEIGHT - MARGIN)
        )

        if distance(point, DRONE_START) < 200:
            continue

        if point_in_obstacles(
            point, obstacles, TARGET_RADIUS + 15
        ):
            continue

        return point

    # Fallback location if random placement repeatedly fails.
    return (WIDTH - MARGIN, HEIGHT // 2)


def find_path(start, target, obstacles):
    """
    Find a path using a visibility graph and Dijkstra's algorithm.
    This supports multiple rectangular obstacles.
    """
    padding = DRONE_RADIUS + 8
    nodes = [start, target]
    corner_margin = padding + 3

    # Add safe corners around every obstacle.
    for obstacle in obstacles:
        safe = obstacle.inflate(
            corner_margin * 2,
            corner_margin * 2
        )

        corners = [
            (safe.left, safe.top),
            (safe.right, safe.top),
            (safe.right, safe.bottom),
            (safe.left, safe.bottom)
        ]

        for x, y in corners:
            if (
                MARGIN <= x <= WIDTH - MARGIN
                and MARGIN <= y <= HEIGHT - MARGIN
                and not point_in_obstacles(
                    (x, y), obstacles, padding
                )
            ):
                nodes.append((float(x), float(y)))

    # Build the visibility graph.
    graph = [[] for _ in nodes]

    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            if not line_blocked(
                nodes[i], nodes[j], obstacles, padding
            ):
                cost = distance(nodes[i], nodes[j])
                graph[i].append((j, cost))
                graph[j].append((i, cost))

    # Dijkstra's shortest-path search.
    costs = [float("inf")] * len(nodes)
    previous = [None] * len(nodes)
    visited = [False] * len(nodes)
    costs[0] = 0

    for _ in range(len(nodes)):
        current = None
        best_cost = float("inf")

        for i in range(len(nodes)):
            if not visited[i] and costs[i] < best_cost:
                current = i
                best_cost = costs[i]

        if current is None or current == 1:
            break

        visited[current] = True

        for neighbor, edge_cost in graph[current]:
            new_cost = costs[current] + edge_cost

            if new_cost < costs[neighbor]:
                costs[neighbor] = new_cost
                previous[neighbor] = current

    if costs[1] == float("inf"):
        return None

    path = []
    current = 1

    while current is not None:
        path.append(nodes[current])
        current = previous[current]

    path.reverse()
    return path[1:]


class Drone:
    def __init__(self):
        self.x, self.y = map(float, DRONE_START)
        self.radius = DRONE_RADIUS
        self.speed = DRONE_SPEED
        self.path = []
        self.path_index = 0
        self.found = False
        self.no_path = False

    def plan(self, target, obstacles):
        self.path = find_path(
            (self.x, self.y), target, obstacles
        )

        self.path_index = 0

        if self.path is None:
            self.path = []
            self.no_path = True
        else:
            self.no_path = False

    def move(self, target):
        if self.found or self.no_path:
            return

        if self.path_index >= len(self.path):
            if distance((self.x, self.y), target) < 20:
                self.found = True
                print("Target found:", target)
            return

        goal = self.path[self.path_index]
        d = distance((self.x, self.y), goal)

        if d <= self.speed:
            self.x, self.y = goal
            self.path_index += 1

            if self.path_index >= len(self.path):
                if distance((self.x, self.y), target) < 20:
                    self.found = True
                    print("Target found:", target)
            return

        dx = (goal[0] - self.x) / d
        dy = (goal[1] - self.y) / d

        self.x += dx * self.speed
        self.y += dy * self.speed


def reset_simulation():
    obstacles = generate_obstacles()
    target = generate_target(obstacles)
    drone = Drone()
    drone.plan(target, obstacles)
    return drone, target, obstacles


drone, target, obstacles = reset_simulation()

running = True

while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_r:
                drone, target, obstacles = reset_simulation()

    drone.move(target)

    screen.fill(WHITE)

    # Draw obstacles.
    for obstacle in obstacles:
        pygame.draw.rect(screen, GRAY, obstacle)

    # Draw target.
    pygame.draw.circle(
        screen, RED,
        (int(target[0]), int(target[1])),
        TARGET_RADIUS
    )

    # Draw planned path.
    if drone.path and not drone.no_path:
        route = [(int(drone.x), int(drone.y))]
        route.extend(
            (int(x), int(y))
            for x, y in drone.path[drone.path_index:]
        )

        if len(route) > 1:
            pygame.draw.lines(
                screen, YELLOW, False, route, 2
            )

    # Draw remaining waypoints.
    for waypoint in drone.path[drone.path_index:]:
        pygame.draw.circle(
            screen, GREEN,
            (int(waypoint[0]), int(waypoint[1])),
            5
        )

    # Draw drone.
    pygame.draw.circle(
        screen, BLUE,
        (int(drone.x), int(drone.y)),
        drone.radius
    )

    if drone.found:
        status = "Target found! Press R to restart"
        status_color = GREEN
    elif drone.no_path:
        status = "No path found! Press R to retry"
        status_color = RED
    else:
        status = "Searching... Press R for new layout"
        status_color = BLACK

    screen.blit(
        font.render(status, True, status_color),
        (15, 15)
    )

    screen.blit(
        font.render(
            f"Obstacles: {len(obstacles)}",
            True, BLACK
        ),
        (15, 42)
    )

    pygame.display.flip()
    clock.tick(60)

pygame.quit()
sys.exit()