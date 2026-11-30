import copy
import heapq
import io
import math
import os
import time
import pygame
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pathfinding_algorithms import (
    BidirectionalSearch,
    get_8_neighbors,
    get_jps_successors,
    reconstruct_path,
    sample_polyline,
    search_heuristic,
    search_priority,
    theta_star_parent,
    theta_waypoints,
)

# Open the window centered on the screen
os.environ["SDL_VIDEO_CENTERED"] = "1"

# Base dimensions in windowed mode
BASE_CELL_SIZE = 32
COLS = 26
ROWS = 20

BASE_GRID_W = COLS * BASE_CELL_SIZE       # 832 pixels
BASE_GRID_H = ROWS * BASE_CELL_SIZE      # 640 pixels
SIDEBAR_WIDTH = 270
BASE_WIDTH = BASE_GRID_W + SIDEBAR_WIDTH  # 1102 pixels
BASE_HEIGHT = BASE_GRID_H               # 640 pixels

pygame.init()
WIN = pygame.display.set_mode((BASE_WIDTH, BASE_HEIGHT), pygame.NOFRAME)
pygame.display.set_caption("Pathfinding Lab — Cat Meme Edition")

FONT_TITLE = pygame.font.SysFont("segoeui", 18, bold=True)
FONT_BOLD = pygame.font.SysFont("segoeui", 14, bold=True)
FONT_REG = pygame.font.SysFont("segoeui", 13)
FONT_SMALL = pygame.font.SysFont("segoeui", 12, bold=True)
FONT_MONO = pygame.font.SysFont("consolas", 13, bold=True)

# Color palette
WHITE = (255, 255, 255)
GRID_LINE = (224, 229, 236)
WALL_COLOR = (45, 55, 72)
START_COLOR = (16, 185, 129)
END_COLOR = (239, 68, 68)
OPEN_COLOR = (125, 211, 252)
CLOSED_COLOR = (165, 180, 252)
OPEN_B_COLOR = (251, 207, 232)    # Bidirectional A*: search coming from the goal
CLOSED_B_COLOR = (249, 168, 212)
SCAN_COLOR = (224, 242, 254)
PATH_COLOR = (245, 158, 11)
PATH_OUTLINE_COLOR = (180, 83, 9)
JUMP_DOT_COLOR = (30, 58, 138)

SIDEBAR_BG = (15, 23, 42)
CARD_BG = (30, 41, 59)
CARD_ACTIVE = (14, 116, 144)
TEXT_LIGHT = (241, 245, 249)
TEXT_MUTED = (148, 163, 184)
ACCENT_CYAN = (56, 189, 248)
BTN_GREEN = (16, 185, 129)
BTN_CHART = (37, 99, 235)
BTN_CHART_HOVER = (59, 130, 246)
BTN_RED = (220, 38, 38)
BTN_RED_HOVER = (239, 68, 68)
BTN_MAX = (51, 65, 85)
BTN_MAX_HOVER = (71, 85, 105)

ALGO_LIST = [
    "Standard A*", "Weighted A*", "JPS", "Dijkstra",
    "Theta*", "Bidirectional A*", "Greedy Best-First",
]
ALGO_ITEMS = [
    ("1", "Standard A*"),
    ("2", "Weighted A*"),
    ("3", "JPS"),
    ("4", "Dijkstra"),
    ("5", "Theta*"),
    ("6", "Bidirectional A*"),
    ("7", "Greedy Best-First"),
]
KEY_TO_ALGO = {getattr(pygame, f"K_{key}"): name for key, name in ALGO_ITEMS}
# Short names for the small header badge in multi-grid mode
SHORT_NAMES = {"Bidirectional A*": "Bidir. A*", "Greedy Best-First": "Greedy BFS"}
# Wrapped names for the bar-chart x axis
CHART_NAMES = {"Bidirectional A*": "Bidirectional\nA*", "Greedy Best-First": "Greedy\nBest-First"}
LAYOUT_MODES = [(1, "1 Grid"), (2, "2 Grids"), (4, "4 Grids")]


# =========================================================
# Load GIF frames or cat meme images (thinking, walking, dancing)
# =========================================================
def load_cat_frames(base_name):
    """Load gif/png/jpg files as a list of Pygame surfaces"""
    frames = []
    for ext in (".gif", ".png", ".jpg", ".jpeg", ".webp"):
        path = base_name + ext
        if os.path.exists(path):
            try:
                pil_img = Image.open(path)
                n_frames = getattr(pil_img, "n_frames", 1)
                for i in range(n_frames):
                    pil_img.seek(i)
                    rgba = pil_img.convert("RGBA")
                    surf = pygame.image.fromstring(rgba.tobytes(), rgba.size, "RGBA").convert_alpha()
                    frames.append(surf)
                if frames:
                    return frames
            except Exception:
                pass
    return frames


CAT_THINK_FRAMES = load_cat_frames("cat_think")
CAT_WALK_FRAMES = load_cat_frames("cat_walk")
CAT_DANCE_FRAMES = load_cat_frames("cat_dance")


def draw_fallback_cat(win, rect, mode="think"):
    """Draw a cartoon fallback cat if image/gif files are missing next to the script"""
    t = pygame.time.get_ticks() / 130.0
    bob_y = int(abs(math.sin(t * 2)) * (-8 if mode == "dance" else -2))
    sway_x = int(math.cos(t * 1.5) * (6 if mode == "dance" else 0))

    cx = rect.centerx + sway_x
    cy = rect.centery + bob_y
    r = max(10, int(rect.width * 0.38))

    body_col = (255, 250, 240) if mode == "dance" else (248, 250, 252)
    ear_col = (244, 114, 182) if mode == "dance" else (148, 163, 184)

    left_ear = [(cx - r + 2, cy - 2), (cx - r, cy - r - 5), (cx - 2, cy - r + 2)]
    right_ear = [(cx + r - 2, cy - 2), (cx + r, cy - r - 5), (cx + 2, cy - r + 2)]
    pygame.draw.polygon(win, body_col, left_ear)
    pygame.draw.polygon(win, body_col, right_ear)
    pygame.draw.polygon(win, (30, 41, 59), left_ear, 2)
    pygame.draw.polygon(win, (30, 41, 59), right_ear, 2)

    pygame.draw.circle(win, body_col, (cx, cy), r)
    pygame.draw.circle(win, (30, 41, 59), (cx, cy), r, 2)

    eye_y = cy - 2
    if mode == "dance":
        pygame.draw.line(win, (15, 23, 42), (cx - r // 2 - 3, eye_y), (cx - r // 2, eye_y - 4), 2)
        pygame.draw.line(win, (15, 23, 42), (cx - r // 2, eye_y - 4), (cx - r // 2 + 3, eye_y), 2)
        pygame.draw.line(win, (15, 23, 42), (cx + r // 2 - 3, eye_y), (cx + r // 2, eye_y - 4), 2)
        pygame.draw.line(win, (15, 23, 42), (cx + r // 2, eye_y - 4), (cx + r // 2 + 3, eye_y), 2)
        arm_offset = int(math.sin(t * 3) * 7)
        pygame.draw.line(win, body_col, (cx - r, cy + 3), (cx - r - 9, cy - 8 + arm_offset), 4)
        pygame.draw.line(win, body_col, (cx + r, cy + 3), (cx + r + 9, cy - 8 - arm_offset), 4)
    elif mode == "think":
        pygame.draw.circle(win, (15, 23, 42), (cx - r // 3, eye_y - 2), 2)
        pygame.draw.circle(win, (15, 23, 42), (cx + r // 3, eye_y - 2), 2)
    else:
        pygame.draw.circle(win, (15, 23, 42), (cx - r // 3, eye_y), 3)
        pygame.draw.circle(win, (15, 23, 42), (cx + r // 3, eye_y), 3)

    pygame.draw.circle(win, ear_col, (cx, cy + 2), 2)


def draw_cat_sprite(win, cell_rect, frames, mode="think"):
    """Draw the cat meme with proportional dimensions for each state:
    - think (start): single cell size (1.15x) so it does not cover adjacent cells
    - walk (path): large and clear (2.2x)
    - dance (goal): extra large and celebratory (2.8x)
    """
    if mode == "think":
        multiplier = 1.15
        min_px = 20
    elif mode == "walk":
        multiplier = 2.2
        min_px = 32
    else:  # dance
        multiplier = 2.8
        min_px = 38

    scale_px = max(min_px, int(cell_rect.width * multiplier))
    draw_rect = pygame.Rect(0, 0, scale_px, scale_px)
    draw_rect.center = cell_rect.center

    if frames:
        speed_ms = 60 if mode == "dance" else (95 if mode == "walk" else 110)
        frame_idx = (pygame.time.get_ticks() // speed_ms) % len(frames)
        scaled = pygame.transform.smoothscale(frames[frame_idx], (scale_px, scale_px))
        win.blit(scaled, draw_rect)
    else:
        draw_fallback_cat(win, draw_rect, mode=mode)


class Cell:
    def __init__(self, row, col):
        self.row = row
        self.col = col
        self.state = "EMPTY"
        self.is_jump_point = False


def create_base_grid():
    return [[Cell(r, c) for c in range(COLS)] for r in range(ROWS)]


def clear_search_on_grid(grid):
    for row in grid:
        for cell in row:
            cell.is_jump_point = False
            if cell.state in ("OPEN", "CLOSED", "OPEN_B", "CLOSED_B", "SCAN", "PATH"):
                cell.state = "EMPTY"


def save_snapshot(base_grid, start_pos, end_pos):
    states = [[cell.state for cell in row] for row in base_grid]
    return (states, start_pos, end_pos)


def restore_snapshot(base_grid, snapshot):
    states, start_pos, end_pos = snapshot
    for r in range(ROWS):
        for c in range(COLS):
            base_grid[r][c].state = states[r][c]
            base_grid[r][c].is_jump_point = False
    return start_pos, end_pos


def build_instances(base_grid, start_pos, end_pos, algo_names):
    """Create independent grid instances along with cat states (think / walk / dance)"""
    instances = []
    for algo in algo_names:
        g_copy = copy.deepcopy(base_grid)
        clear_search_on_grid(g_copy)
        instances.append({
            "algo": algo,
            "grid": g_copy,
            "open_heap": [(0.0, 0, start_pos)] if (start_pos and end_pos) else [],
            "counter": 0,
            "came_from": {},
            "g_score": {start_pos: 0.0} if start_pos else {},
            "closed_set": set(),
            "expanded": 0,
            "cost": 0.0,
            "time_ms": 0.0,
            "done": False,
            "cat_mode": "think",
            "cat_pos": start_pos,
            "path_cells": [],
            "path_line": [],   # Theta*: corner points of the any-angle line (drawn as a free line)
            "path_idx": 0,
            "bi": BidirectionalSearch(start_pos, end_pos)
            if (algo == "Bidirectional A*" and start_pos and end_pos) else None,
            "compute_ms": 0.0,
        })
    return instances


def _advance_instance(inst, start_pos, end_pos):
    """Advance one step of the algorithm and transition cat state between think, walk, and dance"""
    if inst["done"]:
        return

    grid = inst["grid"]
    algo = inst["algo"]

    # Cat walking stage along the orange path toward the goal
    if inst["path_cells"]:
        inst["cat_mode"] = "walk"
        if inst["path_idx"] < len(inst["path_cells"]):
            r, c = inst["path_cells"][inst["path_idx"]]
            # Theta* draws a free line instead of painting squares
            if not inst["path_line"] and (r, c) not in (start_pos, end_pos):
                grid[r][c].state = "PATH"
            inst["cat_pos"] = (r, c)
            inst["path_idx"] += 1
        else:
            inst["cat_pos"] = end_pos
            inst["cat_mode"] = "dance"
            inst["done"] = True
        return

    # Bidirectional A* keeps its own two open lists, so it has its own step
    if algo == "Bidirectional A*":
        bi = inst["bi"]
        if bi is None:
            inst["done"] = True
            return

        searching = bi.step(grid, ROWS, COLS) is not None
        inst["expanded"] = bi.expanded
        if searching:
            return

        # Search is over: either a path was found or none exists
        cost, cells = bi.build_path()
        inst["cost"] = cost
        inst["path_cells"] = cells
        if cells:
            inst["cat_mode"] = "walk"
        elif bi.meet is not None:  # start == goal
            inst["cat_pos"] = end_pos
            inst["cat_mode"] = "dance"
            inst["done"] = True
        else:  # no path
            inst["done"] = True
        return

    open_heap = inst["open_heap"]
    closed_set = inst["closed_set"]

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current not in closed_set:
            break
    else:
        inst["done"] = True
        return

    closed_set.add(current)
    inst["expanded"] += 1

    if current == end_pos:
        cost, cells = reconstruct_path(
            grid, inst["came_from"], start_pos, end_pos, ROWS, COLS, algo
        )
        if algo == "Theta*":
            # Keep only the corner points; the cat walks along the straight segments between them
            inst["path_line"] = theta_waypoints(inst["came_from"], start_pos, end_pos)
            cells = sample_polyline(inst["path_line"], 1.0)
        inst["cost"] = cost
        inst["path_cells"] = cells
        if cells:
            inst["cat_mode"] = "walk"
        else:
            inst["cat_pos"] = end_pos
            inst["cat_mode"] = "dance"
            inst["done"] = True
        return

    if current != start_pos:
        grid[current[0]][current[1]].state = "CLOSED"

    if algo == "JPS":
        parent = inst["came_from"].get(current, None)
        next_nodes = get_jps_successors(
            grid, current, parent, end_pos, ROWS, COLS, lambda: None
        )
    else:
        next_nodes = get_8_neighbors(grid, current[0], current[1], ROWS, COLS)

    for neighbor, step_cost in next_nodes:
        if neighbor in closed_set:
            continue

        parent_node = current
        tentative_g = inst["g_score"][current] + step_cost
        if algo == "Theta*":
            parent_node, tentative_g = theta_star_parent(
                grid, inst["came_from"], inst["g_score"], current, neighbor, step_cost, ROWS, COLS
            )

        if tentative_g < inst["g_score"].get(neighbor, float("inf")):
            inst["came_from"][neighbor] = parent_node
            inst["g_score"][neighbor] = tentative_g
            h = search_heuristic(algo, neighbor, end_pos)
            f = search_priority(algo, tentative_g, h)

            if algo == "JPS":
                grid[neighbor[0]][neighbor[1]].is_jump_point = True

            inst["counter"] += 1
            heapq.heappush(open_heap, (f, inst["counter"], neighbor))
            if neighbor != end_pos:
                grid[neighbor[0]][neighbor[1]].state = "OPEN"


def step_instance(inst, start_pos, end_pos):
    """
    Advance one step and accumulate ONLY the algorithm's own compute time in inst["time_ms"].
    Rendering, the per-frame delay and the cat-walking animation are not counted
    (same rule as Stopwatch in pathfinding_algorithms.py).
    """
    if inst["done"]:
        return
    searching = not inst["path_cells"]  # once the path exists, steps are only animation
    t0 = time.perf_counter()
    _advance_instance(inst, start_pos, end_pos)
    if searching:
        inst["compute_ms"] += (time.perf_counter() - t0) * 1000
        inst["time_ms"] = inst["compute_ms"]


def format_ms(ms):
    """Readable duration with the right unit: values from 1000 ms up are shown in seconds"""
    if ms >= 1000:
        return f"{ms / 1000:.2f} s"
    if ms >= 100:
        return f"{ms:.0f} ms"
    if ms >= 10:
        return f"{ms:.1f} ms"
    return f"{ms:.2f} ms"


def time_label(inst):
    """Execution time text. While the search is still animating we show '...', because the
    animation runs at ~25 ms per frame (seconds of wall time) while the algorithm itself
    needs only a few ms in total, so a live counter would look like it is counting seconds."""
    finished = bool(inst["path_cells"]) or inst["done"]
    if inst["expanded"] > 0 and not finished:
        return "..."
    return format_ms(inst["time_ms"])


def generate_comparison_chart_surface(instances, target_w, target_h):
    labels = []
    for i, inst in enumerate(instances):
        lbl = CHART_NAMES.get(inst["algo"], inst["algo"])
        if sum(1 for x in instances if x["algo"] == inst["algo"]) > 1:
            lbl = f"{lbl}\n(Grid {i + 1})"
        labels.append(lbl)

    expanded_vals = [inst["expanded"] for inst in instances]
    cost_vals = [round(inst["cost"], 2) for inst in instances]
    time_vals = [round(inst["time_ms"], 1) for inst in instances]

    palette = ["#38BDF8", "#F59E0B", "#10B981", "#A78BFA"]
    bar_colors = [palette[i % len(palette)] for i in range(len(instances))]

    plt.rcParams["font.sans-serif"] = "DejaVu Sans"
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 7.2), dpi=160)
    fig.patch.set_facecolor("#0F172A")

    metrics = [
        ("Nodes Expanded\n(Lower = Smarter Search)", expanded_vals, "Nodes"),
        ("Path Cost\n(Lower = More Optimal)", cost_vals, "Cost"),
        ("Execution Time (ms)\n(Lower = Faster)", time_vals, "Time (ms)"),
    ]

    for ax, (title, vals, ylabel) in zip(axes, metrics):
        ax.set_facecolor("#1E293B")
        bars = ax.bar(labels, vals, color=bar_colors, width=0.52, edgecolor="#E2E8F0", linewidth=1.1)
        ax.set_title(title, fontsize=13, fontweight="bold", color="#F8FAFC", pad=16)
        ax.set_ylabel(ylabel, fontsize=12, fontweight="bold", color="#CBD5E1")
        ax.tick_params(axis="x", colors="#F1F5F9", labelsize=10.5)
        ax.tick_params(axis="y", colors="#94A3B8", labelsize=10.5)
        ax.yaxis.grid(True, linestyle="--", alpha=0.35, color="#64748B")
        ax.set_axisbelow(True)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.spines["left"].set_color("#475569")
        ax.spines["bottom"].set_color("#475569")

        max_v = max(vals) if vals and max(vals) > 0 else 1
        ax.set_ylim(0, max_v * 1.24)

        for bar, val in zip(bars, vals):
            val_str = f"{val}" if isinstance(val, int) else f"{val:.1f}"
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bar.get_height() + max_v * 0.03,
                val_str,
                ha="center",
                va="bottom",
                fontsize=12,
                fontweight="bold",
                color="#FFFFFF",
            )

    fig.suptitle(
        "Pathfinding Algorithms Performance Comparison",
        fontsize=17,
        fontweight="bold",
        color="#38BDF8",
        y=0.97,
    )
    plt.tight_layout(rect=[0.01, 0.02, 0.99, 0.91])
    plt.savefig("comparison_chart.png", dpi=220, facecolor=fig.get_facecolor())

    buf = io.BytesIO()
    plt.savefig(buf, format="png", dpi=160, facecolor=fig.get_facecolor())
    plt.close(fig)
    buf.seek(0)

    chart_surf = pygame.image.load(buf, "chart.png").convert_alpha()
    chart_surf = pygame.transform.smoothscale(chart_surf, (target_w, target_h))
    return chart_surf


def get_ui_layout(win):
    w, h = win.get_size()
    grid_w = w - SIDEBAR_WIDTH
    grid_h = h

    close_rect = pygame.Rect(w - 44, 12, 32, 32)
    full_rect = pygame.Rect(w - 82, 12, 32, 32)

    layout_rects = {}
    btn_w = (SIDEBAR_WIDTH - 44) // 3
    for i, (count, _) in enumerate(LAYOUT_MODES):
        layout_rects[count] = pygame.Rect(grid_w + 18 + i * (btn_w + 4), 170, btn_w, 26)

    algo_rects = {}
    for idx, (_, name) in enumerate(ALGO_ITEMS):
        algo_rects[name] = pygame.Rect(grid_w + 18, 222 + idx * 29, SIDEBAR_WIDTH - 36, 26)

    run_rect = pygame.Rect(grid_w + 18, 428, SIDEBAR_WIDTH - 36, 34)
    chart_rect = pygame.Rect(grid_w + 18, 466, SIDEBAR_WIDTH - 36, 30)
    reset_rect = pygame.Rect(grid_w + 18, 502, (SIDEBAR_WIDTH - 44) // 2, 28)
    undo_rect = pygame.Rect(grid_w + 26 + (SIDEBAR_WIDTH - 44) // 2, 502, (SIDEBAR_WIDTH - 44) // 2, 28)
    clear_rect = pygame.Rect(grid_w + 18, 534, SIDEBAR_WIDTH - 36, 26)

    return {
        "W": w,
        "H": h,
        "GRID_W": grid_w,
        "GRID_H": grid_h,
        "CLOSE": close_rect,
        "FULL": full_rect,
        "LAYOUTS": layout_rects,
        "ALGOS": algo_rects,
        "RUN": run_rect,
        "CHART": chart_rect,
        "RESET": reset_rect,
        "UNDO": undo_rect,
        "CLEAR": clear_rect,
    }


def get_viewport_rects(grid_count, grid_w, grid_h):
    if grid_count == 1:
        return [pygame.Rect(0, 0, grid_w, grid_h)]
    elif grid_count == 2:
        w = grid_w // 2
        return [
            pygame.Rect(0, 0, w, grid_h),
            pygame.Rect(w, 0, grid_w - w, grid_h),
        ]
    else:
        w = grid_w // 2
        h = grid_h // 2
        return [
            pygame.Rect(0, 0, w, h),
            pygame.Rect(w, 0, grid_w - w, h),
            pygame.Rect(0, h, w, grid_h - h),
            pygame.Rect(w, h, grid_w - w, grid_h - h),
        ]


def compute_grid_geometry(vp_rect, has_header):
    header_h = 34 if has_header else 0
    pad = 8 if has_header else 0
    avail_w = vp_rect.width - 2 * pad
    avail_h = vp_rect.height - header_h - 2 * pad
    cell_s = max(8, min(avail_w // COLS, avail_h // ROWS))
    gw = cell_s * COLS
    gh = cell_s * ROWS
    ox = vp_rect.x + (vp_rect.width - gw) // 2
    oy = vp_rect.y + header_h + (vp_rect.height - header_h - gh) // 2
    return ox, oy, cell_s, gw, gh, header_h


def draw_fullscreen_icon(win, rect, is_fullscreen):
    cx, cy = rect.center
    if not is_fullscreen:
        box = pygame.Rect(cx - 7, cy - 7, 14, 14)
        pygame.draw.rect(win, WHITE, box, width=2, border_radius=2)
    else:
        back_box = pygame.Rect(cx - 4, cy - 7, 11, 11)
        front_box = pygame.Rect(cx - 7, cy - 4, 11, 11)
        pygame.draw.rect(win, TEXT_MUTED, back_box, width=2, border_radius=2)
        pygame.draw.rect(win, BTN_MAX, front_box)
        pygame.draw.rect(win, WHITE, front_box, width=2, border_radius=2)


def draw_single_viewport(win, vp_rect, inst, has_header, start_pos, end_pos):
    color_map = {
        "EMPTY": WHITE,
        "START": START_COLOR,
        "END": END_COLOR,
        "WALL": WALL_COLOR,
        "OPEN": OPEN_COLOR,
        "CLOSED": CLOSED_COLOR,
        "OPEN_B": OPEN_B_COLOR,
        "CLOSED_B": CLOSED_B_COLOR,
        "SCAN": SCAN_COLOR,
        "PATH": PATH_COLOR,
    }

    pygame.draw.rect(win, (241, 245, 249), vp_rect)
    ox, oy, cell_s, gw, gh, header_h = compute_grid_geometry(vp_rect, has_header)
    grid = inst["grid"]

    header_btn_rect = None
    if has_header:
        hbar = pygame.Rect(vp_rect.x, vp_rect.y, vp_rect.width, header_h)
        pygame.draw.rect(win, (30, 41, 59), hbar)

        header_btn_rect = pygame.Rect(vp_rect.x + 8, vp_rect.y + 4, 138, 26)
        pygame.draw.rect(win, CARD_ACTIVE, header_btn_rect, border_radius=5)
        algo_lbl = FONT_SMALL.render(f"{SHORT_NAMES.get(inst['algo'], inst['algo'])}  ▾", True, WHITE)
        win.blit(algo_lbl, (header_btn_rect.x + 8, header_btn_rect.y + 5))

        stat_str = f"Exp: {inst['expanded']} | Cost: {inst['cost']:.1f} | {time_label(inst)}"
        stat_s = FONT_MONO.render(stat_str, True, ACCENT_CYAN)
        win.blit(stat_s, (vp_rect.right - stat_s.get_width() - 10, vp_rect.y + 9))

    for r in range(ROWS):
        for c in range(COLS):
            cell = grid[r][c]
            cx = ox + c * cell_s
            cy = oy + r * cell_s
            pygame.draw.rect(win, color_map[cell.state], (cx, cy, cell_s, cell_s))
            if cell.is_jump_point and cell.state not in ("START", "END", "WALL"):
                pygame.draw.circle(
                    win,
                    JUMP_DOT_COLOR,
                    (cx + cell_s // 2, cy + cell_s // 2),
                    max(3, cell_s // 4),
                )

    for r in range(ROWS + 1):
        pygame.draw.line(win, GRID_LINE, (ox, oy + r * cell_s), (ox + gw, oy + r * cell_s))
    for c in range(COLS + 1):
        pygame.draw.line(win, GRID_LINE, (ox + c * cell_s, oy), (ox + c * cell_s, oy + gh))

    # Theta* path: one smooth line through the corner points, crossing squares freely
    line = inst.get("path_line")
    if line and len(line) >= 2:
        pts = [(int(ox + (c + 0.5) * cell_s), int(oy + (r + 0.5) * cell_s)) for r, c in line]
        lw = max(3, cell_s // 5)
        for color, width in ((PATH_OUTLINE_COLOR, lw + 3), (PATH_COLOR, lw)):
            pygame.draw.lines(win, color, False, pts, width)
            for p in pts:  # round joints so corners have no gaps
                pygame.draw.circle(win, color, p, width // 2)

    # Render the 3 cat meme states
    cat_pos = inst.get("cat_pos") if inst.get("cat_pos") is not None else start_pos
    if cat_pos is not None:
        cr, cc = cat_pos
        # (cr, cc) may be fractional while the cat glides along a Theta* line
        cat_cell_rect = pygame.Rect(0, 0, cell_s, cell_s)
        cat_cell_rect.center = (int(ox + (cc + 0.5) * cell_s), int(oy + (cr + 0.5) * cell_s))
        mode = inst.get("cat_mode", "think")

        if mode == "dance" and end_pos is not None:
            frames = CAT_DANCE_FRAMES or CAT_WALK_FRAMES or CAT_THINK_FRAMES
            draw_cat_sprite(win, cat_cell_rect, frames, mode="dance")
        elif mode == "walk":
            frames = CAT_WALK_FRAMES or CAT_THINK_FRAMES
            draw_cat_sprite(win, cat_cell_rect, frames, mode="walk")
        else:
            frames = CAT_THINK_FRAMES or CAT_WALK_FRAMES
            draw_cat_sprite(win, cat_cell_rect, frames, mode="think")

    if has_header:
        pygame.draw.rect(win, (71, 85, 105), vp_rect, 2)

    return header_btn_rect


def draw_canvas(win, instances, grid_count, is_running, is_fullscreen, chart_surface, start_pos, end_pos):
    ui = get_ui_layout(win)
    w, h = ui["W"], ui["H"]
    grid_w, grid_h = ui["GRID_W"], ui["GRID_H"]

    win.fill((241, 245, 249))
    mouse_pos = pygame.mouse.get_pos()

    viewports = get_viewport_rects(grid_count, grid_w, grid_h)
    has_header = (grid_count > 1)
    header_buttons = []

    for i, vp in enumerate(viewports):
        btn_r = draw_single_viewport(win, vp, instances[i], has_header, start_pos, end_pos)
        header_buttons.append(btn_r)

    # Right sidebar panel
    pygame.draw.rect(win, SIDEBAR_BG, (grid_w, 0, SIDEBAR_WIDTH, h))
    pygame.draw.line(win, (51, 65, 85), (grid_w, 0), (grid_w, h), 2)

    title_surf = FONT_TITLE.render("Pathfinding Lab", True, TEXT_LIGHT)
    win.blit(title_surf, (grid_w + 18, 16))

    full_rect = ui["FULL"]
    full_col = BTN_MAX_HOVER if full_rect.collidepoint(mouse_pos) else BTN_MAX
    pygame.draw.rect(win, full_col, full_rect, border_radius=6)
    draw_fullscreen_icon(win, full_rect, is_fullscreen)

    close_rect = ui["CLOSE"]
    close_col = BTN_RED_HOVER if close_rect.collidepoint(mouse_pos) else BTN_RED
    pygame.draw.rect(win, close_col, close_rect, border_radius=6)
    x_surf = FONT_BOLD.render("X", True, WHITE)
    win.blit(x_surf, x_surf.get_rect(center=close_rect.center))

    stats_card = pygame.Rect(grid_w + 18, 56, SIDEBAR_WIDTH - 36, 92)
    pygame.draw.rect(win, CARD_BG, stats_card, border_radius=8)

    if grid_count == 1:
        inst0 = instances[0]
        stat_rows = [
            ("Nodes Expanded:", f"{inst0['expanded']}"),
            ("Path Cost:", f"{inst0['cost']:.2f}"),
            ("Execution Time:", time_label(inst0)),
        ]
        for i, (label, val) in enumerate(stat_rows):
            y_pos = 63 + i * 27
            lbl_s = FONT_REG.render(label, True, TEXT_MUTED)
            val_s = FONT_MONO.render(val, True, ACCENT_CYAN)
            win.blit(lbl_s, (grid_w + 30, y_pos))
            win.blit(val_s, (w - 30 - val_s.get_width(), y_pos))
    else:
        info1 = FONT_BOLD.render("Multi-Grid Compare Mode", True, ACCENT_CYAN)
        info2 = FONT_REG.render("Click each grid's top badge", True, TEXT_LIGHT)
        info3 = FONT_REG.render("to set algorithm, RUN, then", True, TEXT_LIGHT)
        info4 = FONT_REG.render("click Compare Chart [G]!", True, TEXT_MUTED)
        win.blit(info1, (grid_w + 28, 62))
        win.blit(info2, (grid_w + 28, 85))
        win.blit(info3, (grid_w + 28, 104))
        win.blit(info4, (grid_w + 28, 123))

    sec_layout = FONT_SMALL.render("VIEW LAYOUT [M]", True, TEXT_MUTED)
    win.blit(sec_layout, (grid_w + 18, 152))
    for count, label in LAYOUT_MODES:
        r = ui["LAYOUTS"][count]
        active = (grid_count == count)
        pygame.draw.rect(win, CARD_ACTIVE if active else CARD_BG, r, border_radius=6)
        if active:
            pygame.draw.rect(win, ACCENT_CYAN, r, 1, border_radius=6)
        t = FONT_SMALL.render(label, True, WHITE if active else TEXT_LIGHT)
        win.blit(t, t.get_rect(center=r.center))

    sec1 = FONT_SMALL.render("ALGORITHM", True, TEXT_MUTED)
    win.blit(sec1, (grid_w + 18, 202))

    for key_num, name in ALGO_ITEMS:
        rect = ui["ALGOS"][name]
        is_selected = (grid_count == 1 and instances[0]["algo"] == name)
        bg = CARD_ACTIVE if is_selected else CARD_BG
        pygame.draw.rect(win, bg, rect, border_radius=6)
        if is_selected:
            pygame.draw.rect(win, ACCENT_CYAN, rect, width=1, border_radius=6)
        txt = FONT_BOLD.render(f"[{key_num}]  {name}", True, WHITE if is_selected else TEXT_LIGHT)
        win.blit(txt, (rect.x + 12, rect.y + 4))

    run_rect = ui["RUN"]
    run_bg = (217, 119, 6) if is_running else BTN_GREEN
    pygame.draw.rect(win, run_bg, run_rect, border_radius=6)
    run_txt = FONT_BOLD.render("RUNNING..." if is_running else "RUN  [SPACE]", True, WHITE)
    win.blit(run_txt, run_txt.get_rect(center=run_rect.center))

    chart_rect = ui["CHART"]
    chart_bg = BTN_CHART_HOVER if chart_rect.collidepoint(mouse_pos) else BTN_CHART
    pygame.draw.rect(win, chart_bg, chart_rect, border_radius=6)
    chart_txt = FONT_BOLD.render("Compare Chart  [G]", True, WHITE)
    win.blit(chart_txt, chart_txt.get_rect(center=chart_rect.center))

    for r_rect, r_label in [
        (ui["RESET"], "Reset [R]"),
        (ui["UNDO"], "Undo [Ctrl+Z]"),
        (ui["CLEAR"], "Clear All [C]"),
    ]:
        pygame.draw.rect(win, CARD_BG, r_rect, border_radius=6)
        t = FONT_REG.render(r_label, True, TEXT_LIGHT)
        win.blit(t, t.get_rect(center=r_rect.center))

    guide_lines = [
        "1st Click: Start  |  2nd: Goal",
        "Drag L-Click: Draw Walls",
        "Right-Click: Erase Cell",
        "[F]: Fullscreen   [G]: Bar Chart",
    ]
    for i, g in enumerate(guide_lines):
        gs = FONT_REG.render(g, True, TEXT_MUTED)
        win.blit(gs, (grid_w + 20, 566 + i * 17))

    chart_close_rect = None
    if chart_surface is not None:
        overlay = pygame.Surface((w, h), pygame.SRCALPHA)
        overlay.fill((15, 23, 42, 220))
        win.blit(overlay, (0, 0))

        cw, ch = chart_surface.get_size()
        card_pad = 14
        box_w = cw + card_pad * 2
        box_h = ch + 58
        bx = (w - box_w) // 2
        by = (h - box_h) // 2

        modal_rect = pygame.Rect(bx, by, box_w, box_h)
        pygame.draw.rect(win, SIDEBAR_BG, modal_rect, border_radius=12)
        pygame.draw.rect(win, ACCENT_CYAN, modal_rect, width=2, border_radius=12)

        win.blit(chart_surface, (bx + card_pad, by + 12))

        saved_lbl = FONT_REG.render("Saved as 'comparison_chart.png' in project folder", True, TEXT_MUTED)
        win.blit(saved_lbl, (bx + 22, by + box_h - 33))

        chart_close_rect = pygame.Rect(bx + box_w - 150, by + box_h - 42, 132, 32)
        c_col = BTN_RED_HOVER if chart_close_rect.collidepoint(mouse_pos) else BTN_RED
        pygame.draw.rect(win, c_col, chart_close_rect, border_radius=6)
        c_txt = FONT_BOLD.render("Close Chart [G]", True, WHITE)
        win.blit(c_txt, c_txt.get_rect(center=chart_close_rect.center))

    if not is_fullscreen:
        pygame.draw.rect(win, (51, 65, 85), (0, 0, w, h), 2)

    pygame.display.update()
    return header_buttons, ui, chart_close_rect


def screen_to_grid_cell(mx, my, grid_count, grid_w, grid_h):
    viewports = get_viewport_rects(grid_count, grid_w, grid_h)
    has_header = (grid_count > 1)
    for vp in viewports:
        if vp.collidepoint(mx, my):
            ox, oy, cell_s, gw, gh, _ = compute_grid_geometry(vp, has_header)
            if ox <= mx < ox + gw and oy <= my < oy + gh:
                c = (mx - ox) // cell_s
                r = (my - oy) // cell_s
                return int(r), int(c)
    return None


def main():
    global WIN
    base_grid = create_base_grid()
    start_pos = None
    end_pos = None
    grid_count = 1
    selected_algos = ["Standard A*", "Weighted A*", "JPS", "Dijkstra"]
    instances = build_instances(base_grid, start_pos, end_pos, selected_algos[:grid_count])

    history = []
    stroke_saved = False
    is_running = False
    is_fullscreen = False
    chart_surface = None
    running = True
    clock = pygame.time.Clock()

    def open_or_toggle_chart():
        nonlocal chart_surface
        if chart_surface is not None:
            chart_surface = None
        else:
            w, h = WIN.get_size()
            target_w = w - 48
            target_h = h - 82
            chart_surface = generate_comparison_chart_surface(instances, target_w, target_h)

    def toggle_fullscreen():
        nonlocal is_fullscreen, chart_surface
        global WIN
        is_fullscreen = not is_fullscreen
        chart_surface = None
        if is_fullscreen:
            WIN = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
        else:
            WIN = pygame.display.set_mode((BASE_WIDTH, BASE_HEIGHT), pygame.NOFRAME)

    def rebuild():
        nonlocal instances, is_running, chart_surface
        is_running = False
        chart_surface = None
        instances = build_instances(base_grid, start_pos, end_pos, selected_algos[:grid_count])

    def start_race():
        nonlocal is_running, chart_surface
        if start_pos and end_pos:
            chart_surface = None
            rebuild()
            is_running = True

    while running:
        header_buttons, ui, chart_close_rect = draw_canvas(
            WIN, instances, grid_count, is_running, is_fullscreen, chart_surface, start_pos, end_pos
        )

        if is_running:
            all_done = True
            for inst in instances:
                if not inst["done"]:
                    step_instance(inst, start_pos, end_pos)
                    if not inst["done"]:
                        all_done = False
            if all_done:
                is_running = False
            pygame.time.delay(24)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                pos = event.pos

                if chart_surface is not None:
                    if chart_close_rect and chart_close_rect.collidepoint(pos):
                        chart_surface = None
                    continue

                if ui["CLOSE"].collidepoint(pos):
                    running = False
                    break
                if ui["FULL"].collidepoint(pos):
                    toggle_fullscreen()
                    continue
                if ui["CHART"].collidepoint(pos):
                    open_or_toggle_chart()
                    continue

                if grid_count > 1:
                    for idx, btn_r in enumerate(header_buttons):
                        if btn_r and btn_r.collidepoint(pos):
                            cur_idx = ALGO_LIST.index(selected_algos[idx])
                            selected_algos[idx] = ALGO_LIST[(cur_idx + 1) % len(ALGO_LIST)]
                            rebuild()

                for count, _ in LAYOUT_MODES:
                    if ui["LAYOUTS"][count].collidepoint(pos):
                        grid_count = count
                        rebuild()

                for _, name in ALGO_ITEMS:
                    if ui["ALGOS"][name].collidepoint(pos):
                        if grid_count != 1:
                            grid_count = 1
                        selected_algos[0] = name
                        rebuild()

                if ui["RUN"].collidepoint(pos):
                    start_race()
                elif ui["RESET"].collidepoint(pos):
                    rebuild()
                elif ui["UNDO"].collidepoint(pos) and history:
                    start_pos, end_pos = restore_snapshot(base_grid, history.pop())
                    rebuild()
                elif ui["CLEAR"].collidepoint(pos):
                    history.append(save_snapshot(base_grid, start_pos, end_pos))
                    base_grid = create_base_grid()
                    start_pos = None
                    end_pos = None
                    rebuild()

            if event.type == pygame.MOUSEBUTTONUP:
                stroke_saved = False

            if event.type == pygame.KEYDOWN:
                mods = pygame.key.get_mods()
                if event.key == pygame.K_ESCAPE:
                    if chart_surface is not None:
                        chart_surface = None
                    elif is_fullscreen:
                        toggle_fullscreen()
                    else:
                        running = False
                elif event.key == pygame.K_g:
                    open_or_toggle_chart()
                elif event.key in (pygame.K_f, pygame.K_F11):
                    toggle_fullscreen()
                elif event.key == pygame.K_m:
                    cycle = {1: 2, 2: 4, 4: 1}
                    grid_count = cycle[grid_count]
                    rebuild()
                elif event.key in KEY_TO_ALGO:
                    grid_count = 1
                    selected_algos[0] = KEY_TO_ALGO[event.key]
                    rebuild()
                elif event.key == pygame.K_SPACE:
                    start_race()
                elif event.key == pygame.K_r:
                    rebuild()
                elif event.key == pygame.K_z and (mods & pygame.KMOD_CTRL):
                    if history:
                        start_pos, end_pos = restore_snapshot(base_grid, history.pop())
                        rebuild()
                elif event.key == pygame.K_c:
                    history.append(save_snapshot(base_grid, start_pos, end_pos))
                    base_grid = create_base_grid()
                    start_pos = None
                    end_pos = None
                    rebuild()

        if not running:
            break

        if chart_surface is None:
            grid_w, grid_h = ui["GRID_W"], ui["GRID_H"]
            if pygame.mouse.get_pressed()[0]:
                mx, my = pygame.mouse.get_pos()
                if 0 <= mx < grid_w and 0 <= my < grid_h:
                    rc = screen_to_grid_cell(mx, my, grid_count, grid_w, grid_h)
                    if rc is not None:
                        r, c = rc
                        cell = base_grid[r][c]
                        if not stroke_saved:
                            history.append(save_snapshot(base_grid, start_pos, end_pos))
                            stroke_saved = True

                        changed = False
                        if start_pos is None and (r, c) != end_pos:
                            start_pos = (r, c)
                            cell.state = "START"
                            stroke_saved = False
                            changed = True
                        elif end_pos is None and (r, c) != start_pos:
                            end_pos = (r, c)
                            cell.state = "END"
                            stroke_saved = False
                            changed = True
                        elif (r, c) not in (start_pos, end_pos) and cell.state != "WALL":
                            cell.state = "WALL"
                            changed = True

                        if changed:
                            rebuild()

            elif pygame.mouse.get_pressed()[2]:
                mx, my = pygame.mouse.get_pos()
                if 0 <= mx < grid_w and 0 <= my < grid_h:
                    rc = screen_to_grid_cell(mx, my, grid_count, grid_w, grid_h)
                    if rc is not None:
                        r, c = rc
                        if not stroke_saved:
                            history.append(save_snapshot(base_grid, start_pos, end_pos))
                            stroke_saved = True

                        if (r, c) == start_pos:
                            start_pos = None
                        elif (r, c) == end_pos:
                            end_pos = None
                        if base_grid[r][c].state != "EMPTY":
                            base_grid[r][c].state = "EMPTY"
                            rebuild()

        clock.tick(60)

    pygame.quit()


if __name__ == "__main__":
    main()