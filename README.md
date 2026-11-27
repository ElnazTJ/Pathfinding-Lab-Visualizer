# 🧭 Pathfinding Lab — Interactive Algorithm Visualizer

An interactive pathfinding visualizer and benchmarking tool built with **Python** and **Pygame**.

Explore how different pathfinding algorithms work, create custom obstacle maps, and watch up to four algorithms compete side by side in real time — with animated cat sprites! 🐈

The project provides a visual way to explore, understand, and compare classic pathfinding algorithms through interactive simulations and performance charts.

## ✨ Features

### 🔍 Pathfinding Algorithms

Four classic pathfinding algorithms with **8-directional movement** and an **Octile Distance heuristic**:

- **A\* Search** — Uses \(f(n) = g(n) + h(n)\) with an admissible Octile heuristic to find an optimal path.
- **Weighted A\*** — Uses \(f(n) = g(n) + 2.2 \cdot h(n)\) to prioritize faster search, potentially sacrificing path optimality.
- **Jump Point Search (JPS)** — Speeds up A\* on uniform-cost grids by pruning symmetric paths and jumping between important points.
- **Dijkstra's Algorithm** — Uses \(f(n) = g(n)\) as an uninformed search baseline.

### 🏁 Multi-Grid Race Mode

- Run **1, 2, or 4 grids** simultaneously.
- Compare multiple algorithms on identical obstacle maps.
- Watch their search frontiers and exploration patterns in real time.

### 📊 Performance Comparison

Press `G` or click **Compare Chart** to generate a three-panel comparison chart.

The chart compares:

- **Nodes Expanded**
- **Path Cost**
- **Execution Time (ms)**

The generated chart is previewed and automatically saved as `comparison_chart.png`.

### 🧱 Interactive Grid Editor

- Place Start and Goal nodes with mouse clicks.
- Draw obstacles by clicking and dragging.
- Erase cells with right-click.
- Undo previous map edits using `Ctrl + Z`.

### 🐈 Animated Cat Sprites

The cat has three animation states:

- 💭 **Thinking** — At the starting node.
- 🐾 **Walking** — Follows the final orange path.
- 💃 **Dancing** — Celebrates upon reaching the goal.

## 🛠️ Built With

- **Python** — Main programming language
- **Pygame** — Graphics, animations, and interactive interface
- **Pillow** — Image processing
- **Matplotlib** — Performance comparison charts

## 🚀 Installation & Setup

### Prerequisites

- Python 3.x
- pip

### 1. Clone the Repository

```bash
git clone https://github.com/ElnazTJ/Pathfinding-Lab-Visualizer.git
cd Pathfinding-Lab-Visualizer
```

### 2. Install Dependencies

```bash
pip install -r requirements.txt
```

### 3. Run the Application

```bash
python grid_builder.py
```

## 🎮 Controls & Shortcuts

| Input / Key | Action |
|---|---|
| **1st Left-Click** | Place Start Node (Green) |
| **2nd Left-Click** | Place Goal Node (Red) |
| **Left-Click + Drag** | Draw Obstacles / Walls |
| **Right-Click** | Erase Cell |
| `Space` | Run / Race Selected Algorithms |
| `1` – `4` | Select Algorithm in Single-Grid Mode |
| `M` | Cycle Grid Layout (1 / 2 / 4 Grids) |
| `G` | Generate & Save Performance Chart |
| `R` | Reset Search Traces |
| `Ctrl + Z` | Undo Last Map Edit |
| `C` | Clear Entire Grid |
| `F` / `F11` | Toggle Fullscreen |
| `Esc` | Close Chart / Exit Fullscreen / Quit |

**Algorithm Selection:**

| Key | Algorithm |
|---|---|
| `1` | Standard A* |
| `2` | Weighted A* |
| `3` | Jump Point Search (JPS) |
| `4` | Dijkstra |

## 📂 Project Structure

```text
Pathfinding-Lab-Visualizer/
│
├── grid_builder.py
├── pathfinding_algorithms.py
├── requirements.txt
│
├── cat_think.gif
├── cat_walk.gif
├── cat_dance.gif
│
└── README.md
```

### 📄 Main Files

- **`grid_builder.py`** — Main GUI, multi-grid simulation, sprite animations, and chart generation.
- **`pathfinding_algorithms.py`** — Core implementations of A*, Weighted A*, JPS, Dijkstra, and the Octile heuristic.
- **`requirements.txt`** — Required Python packages.
- **Cat GIFs** — Animated sprites used throughout the visualization.
