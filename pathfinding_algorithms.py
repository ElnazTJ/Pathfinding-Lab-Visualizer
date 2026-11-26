import heapq
import math
import time
import pygame

SQRT2 = math.sqrt(2)
VALID_ALGOS = ("Standard A*", "Weighted A*", "JPS", "Dijkstra")

# Additional stats from the last execution (without changing run_pathfinding's return signature)
# expanded: number of expanded nodes, scanned: number of cells scanned by JPS
last_stats = {"expanded": 0, "scanned": 0}


class Stopwatch:
    """Stopwatch that subtracts rendering and delay times from the algorithm's execution time"""

    def __init__(self):
        self.t0 = time.perf_counter()
        self.paused = 0.0

    def timed_pause(self, fn, *args):
        """Execute a visual task (draw/delay/event) without counting it toward algorithm time"""
        s = time.perf_counter()
        result = fn(*args)
        self.paused += time.perf_counter() - s
        return result

    def elapsed_ms(self):
        return (time.perf_counter() - self.t0 - self.paused) * 1000


def heuristic_octile(p1, p2):
    """Octile distance for 8-directional movement (orthogonal=1, diagonal=√2)"""
    dx = abs(p1[0] - p2[0])
    dy = abs(p1[1] - p2[1])
    return (dx + dy) + (SQRT2 - 2) * min(dx, dy)


def is_free(grid, r, c, rows, cols):
    return 0 <= r < rows and 0 <= c < cols and grid[r][c].state != "WALL"


def can_move(grid, r, c, dr, dc, rows, cols):
    """Check if a single step from (r, c) in direction (dr, dc) is possible without cutting wall corners"""
    nr, nc = r + dr, c + dc
    if not is_free(grid, nr, nc, rows, cols):
        return False
    if dr != 0 and dc != 0:
        if not (is_free(grid, r + dr, c, rows, cols) and is_free(grid, r, c + dc, rows, cols)):
            return False
    return True


def get_8_neighbors(grid, r, c, rows, cols):
    """8-directional neighbors for A*, Weighted A*, and Dijkstra"""
    neighbors = []
    dirs = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
    for dr, dc in dirs:
        if can_move(grid, r, c, dr, dc, rows, cols):
            cost = SQRT2 if (dr != 0 and dc != 0) else 1.0
            neighbors.append(((r + dr, c + dc), cost))
    return neighbors


def clear_search_state(grid, rows, cols):
    """Clear previous run traces (search states only; walls/start/end remain untouched)"""
    for r in range(rows):
        for c in range(cols):
            cell = grid[r][c]
            if cell.state in ("OPEN", "CLOSED", "SCAN", "PATH"):
                cell.state = "EMPTY"
            cell.is_jump_point = False


# =========================================================
# Jump Point Search (JPS) Algorithm
# =========================================================
def has_forced_neighbor(grid, r, c, dr, dc, rows, cols):
    """Forced neighbor check for JPS without corner cutting (compatible with can_move)"""
    if dr == 0:
        if not is_free(grid, r - 1, c - dc, rows, cols) and is_free(grid, r - 1, c, rows, cols):
            return True
        if not is_free(grid, r + 1, c - dc, rows, cols) and is_free(grid, r + 1, c, rows, cols):
            return True
    elif dc == 0:
        if not is_free(grid, r - dr, c - 1, rows, cols) and is_free(grid, r, c - 1, rows, cols):
            return True
        if not is_free(grid, r - dr, c + 1, rows, cols) and is_free(grid, r, c + 1, rows, cols):
            return True
    # No forced neighbors exist in diagonal movement; orthogonal sub-jumps handle them
    return False


def jump(grid, r, c, dr, dc, end_pos, rows, cols, draw_fn):
    """Linear or diagonal jump until hitting an obstacle, goal, or jump point"""
    nr, nc = r, c
    while True:
        if not can_move(grid, nr, nc, dr, dc, rows, cols):
            return None

        nr += dr
        nc += dc

        if (nr, nc) == end_pos:
            return (nr, nc)

        if grid[nr][nc].state == "EMPTY":
            grid[nr][nc].state = "SCAN"
            last_stats["scanned"] += 1
            draw_fn()

        if has_forced_neighbor(grid, nr, nc, dr, dc, rows, cols):
            return (nr, nc)

        if dr != 0 and dc != 0:
            if jump(grid, nr, nc, dr, 0, end_pos, rows, cols, draw_fn) is not None:
                return (nr, nc)
            if jump(grid, nr, nc, 0, dc, end_pos, rows, cols, draw_fn) is not None:
                return (nr, nc)


def get_jps_successors(grid, current, parent, end_pos, rows, cols, draw_fn):
    """Determine jump directions from the current node (neighbor pruning)"""
    r, c = current
    if parent is None:
        dirs = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
    else:
        pr, pc = parent
        dr = max(-1, min(1, r - pr))
        dc = max(-1, min(1, c - pc))

        if dr != 0 and dc != 0:
            dirs = [(dr, dc), (dr, 0), (0, dc)]
        elif dr == 0:
            dirs = [(0, dc)]
            if not is_free(grid, r - 1, c - dc, rows, cols) and is_free(grid, r - 1, c, rows, cols):
                dirs += [(-1, 0), (-1, dc)]
            if not is_free(grid, r + 1, c - dc, rows, cols) and is_free(grid, r + 1, c, rows, cols):
                dirs += [(1, 0), (1, dc)]
        else:
            dirs = [(dr, 0)]
            if not is_free(grid, r - dr, c - 1, rows, cols) and is_free(grid, r, c - 1, rows, cols):
                dirs += [(0, -1), (dr, -1)]
            if not is_free(grid, r - dr, c + 1, rows, cols) and is_free(grid, r, c + 1, rows, cols):
                dirs += [(0, 1), (dr, 1)]

    successors = []
    for dr, dc in dirs:
        jp = jump(grid, r, c, dr, dc, end_pos, rows, cols, draw_fn)
        if jp is not None:
            successors.append((jp, heuristic_octile(current, jp)))
    return successors


# =========================================================
# Path Reconstruction (Calculation separated from rendering)
# =========================================================
def build_path(came_from, start_pos, end_pos, is_jps=False):
    """Calculate path cost and cells (without rendering); pure computation, so counted in algorithm time"""
    curr = end_pos
    total_cost = 0.0
    path_cells = []

    while curr in came_from:
        prev = came_from[curr]
        total_cost += heuristic_octile(prev, curr)
        if is_jps:
            r1, c1 = prev
            tr, tc = curr
            while (tr, tc) != (r1, c1):
                path_cells.append((tr, tc))
                tr += 0 if tr == r1 else (1 if r1 > tr else -1)
                tc += 0 if tc == c1 else (1 if c1 > tc else -1)
        else:
            path_cells.append(curr)
        curr = prev

    path_cells.reverse()
    return total_cost, path_cells


def draw_path(grid, path_cells, start_pos, end_pos, draw_fn):
    """Draw the orange path from start to end (visual only)"""
    for r, c in path_cells:
        if (r, c) not in (start_pos, end_pos):
            grid[r][c].state = "PATH"
        draw_fn()
        pygame.time.delay(15)


def run_pathfinding(grid, start_pos, end_pos, rows, cols, algo_name, draw_fn):
    """
    Run the selected algorithm with live color visualization.
    Returns: (expanded nodes count, path cost, net algorithm time in milliseconds)
    Net time excludes rendering, delays, and pygame event processing.
    """
    if algo_name not in VALID_ALGOS:
        raise ValueError(f"Unknown algorithm: {algo_name!r}. Valid options: {VALID_ALGOS}")

    clear_search_state(grid, rows, cols)
    last_stats["expanded"] = 0
    last_stats["scanned"] = 0

    sw = Stopwatch()

    def draw():
        sw.timed_pause(draw_fn)

    def delay(ms):
        sw.timed_pause(pygame.time.delay, ms)

    open_heap = []
    counter = 0
    heapq.heappush(open_heap, (0.0, counter, start_pos))

    came_from = {}
    g_score = {start_pos: 0.0}
    closed_set = set()
    expanded_count = 0

    while open_heap:
        events = sw.timed_pause(pygame.event.get)
        for event in events:
            if event.type == pygame.QUIT:
                # Re-post the event so the main application loop exits cleanly
                pygame.event.post(pygame.event.Event(pygame.QUIT))
                last_stats["expanded"] = expanded_count
                return expanded_count, 0.0, sw.elapsed_ms()

        _, _, current = heapq.heappop(open_heap)

        if current in closed_set:
            continue

        closed_set.add(current)
        expanded_count += 1

        if current == end_pos:
            cost, path_cells = build_path(
                came_from, start_pos, end_pos, is_jps=(algo_name == "JPS")
            )
            elapsed_ms = sw.elapsed_ms()  # Record time before drawing the path
            last_stats["expanded"] = expanded_count
            draw_path(grid, path_cells, start_pos, end_pos, draw_fn)
            return expanded_count, cost, elapsed_ms

        if current != start_pos:
            grid[current[0]][current[1]].state = "CLOSED"

        if algo_name == "JPS":
            parent = came_from.get(current)
            next_nodes = get_jps_successors(grid, current, parent, end_pos, rows, cols, draw)
        else:
            next_nodes = get_8_neighbors(grid, current[0], current[1], rows, cols)

        for neighbor, step_cost in next_nodes:
            if neighbor in closed_set:
                continue

            tentative_g = g_score[current] + step_cost

            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                h = heuristic_octile(neighbor, end_pos)

                if algo_name == "Standard A*":
                    f = tentative_g + h
                elif algo_name == "Weighted A*":
                    f = tentative_g + 2.2 * h
                elif algo_name == "JPS":
                    f = tentative_g + h
                    grid[neighbor[0]][neighbor[1]].is_jump_point = True
                else:  # Dijkstra
                    f = tentative_g

                counter += 1
                heapq.heappush(open_heap, (f, counter, neighbor))

                if neighbor != end_pos:
                    grid[neighbor[0]][neighbor[1]].state = "OPEN"

        draw()
        delay(10)

    last_stats["expanded"] = expanded_count
    return expanded_count, 0.0, sw.elapsed_ms()