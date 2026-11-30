import heapq
import math
import time
import pygame

SQRT2 = math.sqrt(2)
VALID_ALGOS = (
    "Standard A*",
    "Weighted A*",
    "JPS",
    "Dijkstra",
    "Theta*",
    "Bidirectional A*",
    "Greedy Best-First",
)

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


def heuristic_euclid(p1, p2):
    """Straight-line distance. Admissible for any-angle movement (Theta*), where octile would overestimate"""
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def search_heuristic(algo_name, node, goal):
    """Heuristic used by each algorithm (Theta* needs Euclidean, everything else uses octile)"""
    if algo_name == "Theta*":
        return heuristic_euclid(node, goal)
    return heuristic_octile(node, goal)


def search_priority(algo_name, g, h):
    """Priority (f) used to order the open list for each algorithm"""
    if algo_name == "Weighted A*":
        return g + 2.2 * h
    if algo_name == "Dijkstra":
        return g
    if algo_name == "Greedy Best-First":
        return h  # ignores the cost so far, only looks at the estimated distance to the goal
    return g + h  # Standard A*, JPS, Theta*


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
            if cell.state in ("OPEN", "CLOSED", "OPEN_B", "CLOSED_B", "SCAN", "PATH"):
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


# =========================================================
# Theta* (any-angle) helpers
# =========================================================
def line_cells(grid, a, b, rows, cols):
    """
    Cells crossed by the straight segment between the centers of cells a and b
    (a excluded, b included), or None if the segment is blocked.

    Uses the same no-corner-cutting rule as can_move: when the segment passes exactly
    through a cell corner it counts as a diagonal step, which requires both side cells
    to be free. So a straight Theta* edge is always walkable with the same rules as A*.
    """
    r, c = a
    nr_total = abs(b[0] - r)
    nc_total = abs(b[1] - c)
    sr = 1 if b[0] > r else -1
    sc = 1 if b[1] > c else -1

    cells = []
    ir = ic = 0
    while ir < nr_total or ic < nc_total:
        # Compare the parameter t where the segment crosses the next column border
        # ((ic + 0.5) / nc_total) with the next row border ((ir + 0.5) / nr_total)
        decision = (1 + 2 * ic) * nr_total - (1 + 2 * ir) * nc_total
        if decision == 0:  # exactly through a corner -> diagonal step
            if not (is_free(grid, r + sr, c + sc, rows, cols)
                    and is_free(grid, r + sr, c, rows, cols)
                    and is_free(grid, r, c + sc, rows, cols)):
                return None
            r += sr
            c += sc
            ir += 1
            ic += 1
        elif decision < 0:  # crosses a column border first -> horizontal step
            c += sc
            ic += 1
            if not is_free(grid, r, c, rows, cols):
                return None
        else:  # crosses a row border first -> vertical step
            r += sr
            ir += 1
            if not is_free(grid, r, c, rows, cols):
                return None
        cells.append((r, c))
    return cells


def has_line_of_sight(grid, a, b, rows, cols):
    return line_cells(grid, a, b, rows, cols) is not None


def theta_star_parent(grid, came_from, g_score, current, neighbor, step_cost, rows, cols):
    """
    Theta* relaxation. Returns (parent, new_g) for `neighbor`:
- Path 2 (A* style): parent = current, g = g(current) + step cost
- Path 1: if the grandparent can see the neighbor, connect them directly
      (shorter by the triangle inequality), skipping `current`
    """
    parent = came_from.get(current)  # None for the start node
    if parent is not None and has_line_of_sight(grid, parent, neighbor, rows, cols):
        return parent, g_score[parent] + heuristic_euclid(parent, neighbor)
    return current, g_score[current] + step_cost


def build_any_angle_path(grid, came_from, start_pos, end_pos, rows, cols):
    """Theta* path: cost uses straight-line distance; cells are filled in along each straight segment"""
    curr = end_pos
    total_cost = 0.0
    segments = []
    while curr in came_from:
        prev = came_from[curr]
        total_cost += heuristic_euclid(prev, curr)
        segments.append(line_cells(grid, prev, curr, rows, cols) or [curr])
        curr = prev
    path_cells = []
    for seg in reversed(segments):
        path_cells.extend(seg)
    return total_cost, path_cells


def theta_waypoints(came_from, start_pos, end_pos):
    """
    Theta* corner points ordered start -> goal (both included), as (row, col) cell centers.
    Only the real turning points are kept: consecutive points are guaranteed to see each other,
    so a straight line between them never crosses a wall.
    """
    points = [end_pos]
    curr = end_pos
    while curr in came_from:
        curr = came_from[curr]
        points.append(curr)
    points.reverse()
    return points


def sample_polyline(points, step=1.0):
    """
    Points spaced `step` cells apart along the polyline (start excluded, every corner and the
    end included). Coordinates are floats in cell-center units; used to walk along a free line.
    """
    samples = []
    for (r1, c1), (r2, c2) in zip(points, points[1:]):
        n = max(1, math.ceil(math.hypot(r2 - r1, c2 - c1) / step))
        for i in range(1, n + 1):
            t = i / n
            samples.append((r1 + (r2 - r1) * t, c1 + (c2 - c1) * t))
    return samples


def reconstruct_path(grid, came_from, start_pos, end_pos, rows, cols, algo_name):
    """Pick the right path reconstruction for the algorithm. Returns (cost, path_cells)"""
    if algo_name == "Theta*":
        return build_any_angle_path(grid, came_from, start_pos, end_pos, rows, cols)
    return build_path(came_from, start_pos, end_pos, is_jps=(algo_name == "JPS"))


# =========================================================
# Bidirectional A*
# =========================================================
def _mark_open(grid, node, state):
    cell = grid[node[0]][node[1]]
    if cell.state in ("EMPTY", "OPEN", "OPEN_B"):  # never paint over START/END/WALL or the other side's CLOSED
        cell.state = state


def _mark_closed(grid, node, state):
    cell = grid[node[0]][node[1]]
    if cell.state not in ("START", "END", "WALL"):
        cell.state = state


class BidirectionalSearch:
    """
    Bidirectional A*: one A* from start to goal (side 0) and one from goal to start (side 1),
    expanded alternately, one node per step().

    Both sides are complete A* searches (octile is consistent and the grid graph is symmetric).
    The searches only meet through `best` (the cheapest start->goal cost seen through any node
    labelled by both sides). Because min f of either open list is a lower bound on the optimal
    cost, stopping as soon as both lower bounds reach `best` guarantees an optimal path.
    (Stopping at the first node touched by both searches would NOT be optimal.)
    """

    EPS = 1e-9

    def __init__(self, start_pos, end_pos):
        self.start = start_pos
        self.goal = end_pos
        self.targets = (end_pos, start_pos)  # each side heads toward the other side's root
        self.open = [
            [(heuristic_octile(start_pos, end_pos), 0, start_pos)],
            [(heuristic_octile(end_pos, start_pos), 0, end_pos)],
        ]
        self.g = [{start_pos: 0.0}, {end_pos: 0.0}]
        self.came_from = [{}, {}]
        self.closed = [set(), set()]
        self.counter = 0
        self.turn = 0
        self.expanded = 0
        self.finished = False
        self.best = 0.0 if start_pos == end_pos else math.inf
        self.meet = start_pos if start_pos == end_pos else None

    def _top_f(self, side):
        """Smallest f in the open list (dropping stale entries), or inf if the side is exhausted"""
        heap, closed = self.open[side], self.closed[side]
        while heap and heap[0][2] in closed:
            heapq.heappop(heap)
        return heap[0][0] if heap else math.inf

    def is_done(self):
        top_f = self._top_f(0)
        top_b = self._top_f(1)
        if top_f == math.inf or top_b == math.inf:
            return True  # one side explored everything it can reach: path found, or none exists
        return self.best < math.inf and (
            top_f >= self.best - self.EPS and top_b >= self.best - self.EPS
        )

    def step(self, grid, rows, cols):
        """Expand one node (alternating sides). Returns (side, node), or None when the search is over"""
        if self.finished or self.is_done():
            self.finished = True
            return None

        side = self.turn
        self.turn ^= 1
        heap = self.open[side]
        _, _, current = heapq.heappop(heap)  # is_done() already cleaned the top, so it is valid

        self.closed[side].add(current)
        self.expanded += 1
        _mark_closed(grid, current, "CLOSED" if side == 0 else "CLOSED_B")

        target = self.targets[side]
        g_side = self.g[side]
        g_other = self.g[1 - side]
        for neighbor, step_cost in get_8_neighbors(grid, current[0], current[1], rows, cols):
            if neighbor in self.closed[side]:
                continue
            tentative_g = g_side[current] + step_cost
            if tentative_g < g_side.get(neighbor, math.inf):
                g_side[neighbor] = tentative_g
                self.came_from[side][neighbor] = current
                self.counter += 1
                f = tentative_g + heuristic_octile(neighbor, target)
                heapq.heappush(heap, (f, self.counter, neighbor))
                _mark_open(grid, neighbor, "OPEN" if side == 0 else "OPEN_B")

                # The other side already reached this node -> we have a complete start->goal path
                if neighbor in g_other and tentative_g + g_other[neighbor] < self.best:
                    self.best = tentative_g + g_other[neighbor]
                    self.meet = neighbor
        return side, current

    def build_path(self):
        """Returns (cost, path_cells) ordered start -> goal (start excluded); (0.0, []) if no path"""
        if self.meet is None:
            return 0.0, []

        cells = []
        curr = self.meet
        while curr != self.start:  # meet -> start through the forward tree
            cells.append(curr)
            curr = self.came_from[0][curr]
        cells.reverse()

        curr = self.meet
        while curr != self.goal:  # meet -> goal through the backward tree
            curr = self.came_from[1][curr]
            cells.append(curr)

        if self.meet == self.goal and self.start != self.goal:
            cells.append(self.goal)

        cost = 0.0
        prev = self.start
        for cell in cells:
            cost += heuristic_octile(prev, cell)
            prev = cell
        return cost, cells


def draw_path(grid, path_cells, start_pos, end_pos, draw_fn):
    """Draw the orange path from start to end (visual only)"""
    for r, c in path_cells:
        if (r, c) not in (start_pos, end_pos):
            grid[r][c].state = "PATH"
        draw_fn()
        pygame.time.delay(15)


def _run_bidirectional(grid, start_pos, end_pos, rows, cols, sw, draw, delay):
    """Visual runner for Bidirectional A* (same timing rules as run_pathfinding)"""
    bi = BidirectionalSearch(start_pos, end_pos)
    while True:
        events = sw.timed_pause(pygame.event.get)
        for event in events:
            if event.type == pygame.QUIT:
                pygame.event.post(pygame.event.Event(pygame.QUIT))
                last_stats["expanded"] = bi.expanded
                return bi.expanded, 0.0, sw.elapsed_ms()

        if bi.step(grid, rows, cols) is None:
            break
        draw()
        delay(10)

    cost, path_cells = bi.build_path()
    elapsed_ms = sw.elapsed_ms()  # Record time before drawing the path
    last_stats["expanded"] = bi.expanded
    draw_path(grid, path_cells, start_pos, end_pos, draw)
    return bi.expanded, cost, elapsed_ms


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

    if algo_name == "Bidirectional A*":
        return _run_bidirectional(grid, start_pos, end_pos, rows, cols, sw, draw, delay)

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
            cost, path_cells = reconstruct_path(
                grid, came_from, start_pos, end_pos, rows, cols, algo_name
            )
            elapsed_ms = sw.elapsed_ms()  # Record time before drawing the path
            last_stats["expanded"] = expanded_count
            draw_path(grid, path_cells, start_pos, end_pos, draw)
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

            parent_node = current
            tentative_g = g_score[current] + step_cost
            if algo_name == "Theta*":
                parent_node, tentative_g = theta_star_parent(
                    grid, came_from, g_score, current, neighbor, step_cost, rows, cols
                )

            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = parent_node
                g_score[neighbor] = tentative_g
                h = search_heuristic(algo_name, neighbor, end_pos)
                f = search_priority(algo_name, tentative_g, h)

                if algo_name == "JPS":
                    grid[neighbor[0]][neighbor[1]].is_jump_point = True

                counter += 1
                heapq.heappush(open_heap, (f, counter, neighbor))

                if neighbor != end_pos:
                    grid[neighbor[0]][neighbor[1]].state = "OPEN"

        draw()
        delay(10)

    last_stats["expanded"] = expanded_count
    return expanded_count, 0.0, sw.elapsed_ms()