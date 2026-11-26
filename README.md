# 🧭 Pathfinding Lab — Interactive Algorithm Visualizer

An interactive, multi-grid pathfinding visualizer and benchmarking tool built with **Python** and **Pygame**. Design custom obstacle maps, watch four classic pathfinding algorithms race side-by-side in real time with animated cat sprites, and export performance comparison charts.

## ✨ Key Features

- **4 Core Pathfinding Algorithms (8-Directional Movement with Octile Distance):**
  - **Standard A\*** ($f(n) = g(n) + h(n)$) — Uses an admissible Octile heuristic to guarantee the shortest optimal path.
  - **Weighted A\*** ($f(n) = g(n) + 2.2 \cdot h(n)$) — Inflates the heuristic to prioritize search speed over strict path optimality.
  - **Jump Point Search (JPS)** — Accelerates A\* on uniform-cost grids by pruning symmetric paths, scanning straight/diagonal lines, and jumping directly to forced neighbors (visualized with dark blue jump-point markers).
  - **Dijkstra's Algorithm** ($f(n) = g(n)$) — Uninformed search baseline exploring uniformly in all directions.
- **Multi-Grid Race Mode (`1`, `2`, or `4` Grids):** Run up to four algorithms simultaneously on identical maps to visually compare their search frontiers and efficiency in real time.
- **Performance Comparison Charts:** Press `G` (or click **Compare Chart**) to generate, preview, and automatically save a 3-panel bar chart (`comparison_chart.png`) comparing **Nodes Expanded**, **Path Cost**, and **Execution Time (ms)**.
- **Interactive Grid Editor:** Click to place Start/Goal nodes, click-and-drag to draw walls, right-click to erase, and undo actions with `Ctrl+Z`.
- **Animated Cat Sprites:** Transitions through three states—**Thinking** (`cat_think`) at the start node, **Walking** (`cat_walk`) along the final orange path, and **Dancing** (`cat_dance`) upon reaching the goal.

## 🛠️ Installation & Setup

1. **Clone the repository and enter the directory:**

    git clone https://github.com/ElnazTJ/Pathfinding-Lab-Visualizer.git
    cd Pathfinding-Lab-Visualizer

2. **Install the required packages:**

    pip install -r requirements.txt

3. **Run the application:**

    python grid_builder.py

## 🎮 Controls & Shortcuts

| Input / Key | Action |
| :--- | :--- |
| **1st Left-Click** | Place Start Node (Green) |
| **2nd Left-Click** | Place Goal Node (Red) |
| **Left-Click + Drag** | Draw Obstacles / Walls |
| **Right-Click** | Erase Cell |
| **`Space`** | Run / Race Selected Algorithms |
| **`1` – `4`** | Select Algorithm in Single-Grid Mode (`1`: Standard A*, `2`: Weighted A*, `3`: JPS, `4`: Dijkstra) |
| **`M`** | Cycle View Layout (`1 Grid` / `2 Grids` / `4 Grids`) |
| **`G`** | Toggle & Save Performance Comparison Bar Chart |
| **`R`** | Reset Search Traces (Keep Start, Goal & Walls) |
| **`Ctrl + Z`** | Undo Last Map Edit |
| **`C`** | Clear Entire Grid |
| **`F` / `F11`** | Toggle Fullscreen Mode |
| **`Esc`** | Close Chart / Exit Fullscreen / Quit |

## 📂 Project Structure

- `grid_builder.py` — Main GUI, multi-grid simulation engine, sprites & chart generator
- `pathfinding_algorithms.py` — Core pathfinding logic (A*, Weighted A*, JPS, Dijkstra & Octile heuristic)
- `requirements.txt` — Python dependencies (`pygame`, `pillow`, `matplotlib`)
- `cat_think.gif`, `cat_walk.gif`, `cat_dance.gif` — Cat sprite animations
- `README.md` — Project documentation