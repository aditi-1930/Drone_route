import pygame
import heapq
import sys

WIDTH, HEIGHT = 600, 600
ROWS, COLS = 20, 20
CELL_SIZE = WIDTH // COLS

WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
GRAY = (200, 200, 200)
GREEN = (0, 255, 0)
RED = (255, 0, 0)
BLUE = (0, 0, 255)
ORANGE = (255, 165, 0)

FPS = 30

pygame.init()
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Smart Delivery Drone Route Planner")
clock = pygame.time.Clock()

grid = [[0 for _ in range(COLS)] for _ in range(ROWS)]

start = (0, 0)
delivery_points = []
route_computed = False
route = []
full_path = []

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def a_star(grid, start, goal):
    rows, cols = len(grid), len(grid[0])
    open_set = []
    heapq.heappush(open_set, (heuristic(start, goal), 0, start))
    came_from = {}
    cost_so_far = {start: 0}

    while open_set:
        _, cost, current = heapq.heappop(open_set)

        if current == goal:
            path = []
            while current != start:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path

        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]:
            neighbor = (current[0] + dx, current[1] + dy)
            if 0 <= neighbor[0] < rows and 0 <= neighbor[1] < cols:
                if grid[neighbor[0]][neighbor[1]] == 0:
                    new_cost = cost_so_far[current] + 1
                    if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                        cost_so_far[neighbor] = new_cost
                        priority = new_cost + heuristic(neighbor, goal)
                        heapq.heappush(open_set, (priority, new_cost, neighbor))
                        came_from[neighbor] = current
    return None

def compute_path_length(path):
    if path is None or len(path) < 2:
        return float('inf')
    return len(path) - 1

def greedy_tsp(start, delivery_points, grid):
    current = start
    unvisited = delivery_points.copy()
    route = [start]
    total_path = []

    while unvisited:
        nearest = None
        shortest_path = None
        shortest_len = float('inf')
        for point in unvisited:
            path = a_star(grid, current, point)
            length = compute_path_length(path)
            if length < shortest_len:
                shortest_len = length
                nearest = point
                shortest_path = path

        if shortest_path is None:
            break

        if total_path:
            total_path.extend(shortest_path[1:])
        else:
            total_path.extend(shortest_path)
        route.append(nearest)
        unvisited.remove(nearest)
        current = nearest

    path_back = a_star(grid, current, start)
    if path_back:
        total_path.extend(path_back[1:])
        route.append(start)

    return route, total_path

def draw_grid():
    for r in range(ROWS):
        for c in range(COLS):
            rect = pygame.Rect(c*CELL_SIZE, r*CELL_SIZE, CELL_SIZE, CELL_SIZE)
            color = WHITE
            if grid[r][c] == 1:
                color = BLACK
            pygame.draw.rect(screen, color, rect)
            pygame.draw.rect(screen, GRAY, rect, 1)

def draw_points():
    r, c = start
    pygame.draw.rect(screen, GREEN, (c*CELL_SIZE, r*CELL_SIZE, CELL_SIZE, CELL_SIZE))
    for r, c in delivery_points:
        pygame.draw.rect(screen, RED, (c*CELL_SIZE, r*CELL_SIZE, CELL_SIZE, CELL_SIZE))

def draw_path(path, color=BLUE):
    if not path or len(path) < 2:
        return
    for i in range(len(path)-1):
        x1 = path[i][1]*CELL_SIZE + CELL_SIZE//2
        y1 = path[i][0]*CELL_SIZE + CELL_SIZE//2
        x2 = path[i+1][1]*CELL_SIZE + CELL_SIZE//2
        y2 = path[i+1][0]*CELL_SIZE + CELL_SIZE//2
        pygame.draw.line(screen, color, (x1, y1), (x2, y2), 4)

def draw_route_points(route):
    font = pygame.font.SysFont(None, 20)
    for idx, (r, c) in enumerate(route):
        x = c*CELL_SIZE + CELL_SIZE//2
        y = r*CELL_SIZE + CELL_SIZE//2
        pygame.draw.circle(screen, ORANGE, (x, y), CELL_SIZE//3)
        text = font.render(str(idx), True, BLACK)
        text_rect = text.get_rect(center=(x, y))
        screen.blit(text, text_rect)

def main():
    global route_computed, route, full_path

    running = True
    step = 0

    while running:
        clock.tick(FPS)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.MOUSEBUTTONDOWN and not route_computed:
                x, y = pygame.mouse.get_pos()
                row = y // CELL_SIZE
                col = x // CELL_SIZE

                if event.button == 1:
                    if grid[row][col] == 0 and (row, col) != start and (row, col) not in delivery_points:
                        delivery_points.append((row, col))

                elif event.button == 3:
                    if (row, col) in delivery_points:
                        delivery_points.remove((row, col))
                    elif grid[row][col] == 0 and (row, col) != start:
                        grid[row][col] = 1
                    elif grid[row][col] == 1:
                        grid[row][col] = 0

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE and not route_computed:
                    if delivery_points:
                        route, full_path = greedy_tsp(start, delivery_points, grid)
                        route_computed = True
                        step = 0
                    else:
                        print("Add at least one delivery point.")

                elif event.key == pygame.K_r:
                    delivery_points.clear()
                    route_computed = False
                    route.clear()
                    full_path.clear()
                    for r in range(ROWS):
                        for c in range(COLS):
                            if grid[r][c] == 1:
                                grid[r][c] = 0

        screen.fill(WHITE)
        draw_grid()
        draw_points()
        draw_route_points(route if route_computed else [])

        if route_computed:
            if step < len(full_path):
                draw_path(full_path[:step+1])
                step += 1
            else:
                draw_path(full_path)

        pygame.display.flip()

    pygame.quit()
    sys.exit()

if __name__ == "__main__":
    main()
