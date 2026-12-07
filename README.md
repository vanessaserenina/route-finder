# 🗺️ Route Finder — A* vs Greedy Best-First Search

**Compare A* and Greedy Best-First Search on the same trip across Kuala Lumpur.**

> Map data is sourced from **OpenStreetMap** via OSMnx, focused on **Kuala Lumpur, Malaysia**.

[Run the app](#-getting-started) · [Map legend](#-map-legend) · [Algorithm details](#-algorithm-details)

## Workflow

Enter an origin and destination in the Tkinter window. The app maps the locations to the OpenStreetMap road network, runs both searches, and opens a shared Folium map. The window reports distance and computation time for each route and provides separate turn-by-turn directions.

## Example walkthrough

Plan a trip from **KLCC, Kuala Lumpur** to **Brickfields, Kuala Lumpur**. On the map, look for the blue A* and red Greedy Best-First Search lines. Compare the distances and computation times in the app, then open each route's details to see where the directions differ.

## ✨ Features

- 🔵 **A\* Algorithm** — finds the optimal (shortest) path using `f(n) = g(n) + h(n)`
- 🔴 **Greedy Best-First Search** — finds a fast but not necessarily optimal path using only `h(n)`
- 📍 **Geocoding** — converts place names to coordinates using Nominatim (Geopy)
- 🗺️ **Interactive Map** — routes rendered as coloured polylines on a Folium map, auto-opened in browser
- 📋 **Turn-by-turn Directions** — step-by-step navigation instructions for both algorithms
- ⏱️ **Performance Comparison** — displays distance (km) and computation time (seconds) for each algorithm
- 🧭 **Haversine Heuristic** — uses the haversine formula for accurate straight-line distance estimation

---

## 📁 Project Structure

```
route-finder/
├── main.py             # Main application (algorithms, GUI, map rendering)
├── route_map.html      # Generated map output (auto-created on route search)
└── README.md
```

---

## 🚀 Getting Started

### Prerequisites

Python 3.8 or above is recommended.

### Install Dependencies

```bash
pip install osmnx networkx folium geopy
```

> Tkinter is included with standard Python installations. If missing on Linux:
> ```bash
> sudo apt-get install python3-tk
> ```

### Run the App

```bash
python main.py
```

> ⚠️ On first launch, the app downloads the **Kuala Lumpur road network** from OpenStreetMap. This may take a minute depending on your internet connection.

---

## 🖥️ How to Use

1. Launch the app — a small GUI window opens
2. Type a **Start Place** (e.g. `KLCC, Kuala Lumpur`)
3. Type an **End Place** (e.g. `Brickfields, Kuala Lumpur`)
4. Click **Plan Route**
5. The app will:
   - Compute both A\* and GBFS routes
   - Display distances and computation times in the GUI
   - Open an interactive map (`route_map.html`) in your browser
   - Enable the **A\* Route Details** and **GBFS Route Details** buttons
6. Click either details button to view scrollable turn-by-turn directions

---

## 🗺️ Map Legend

| Colour | Meaning |
|---|---|
| 🔵 Blue line | A\* route |
| 🔴 Red line (semi-transparent) | GBFS route |
| 🟢 Green marker | Start point |
| 🔴 Red marker | End point |
| ⬜ Dashed grey line | Walking offset to nearest road node |

---

## 🧠 Algorithm Details

### A\* Search
- Uses evaluation function: `f(n) = g(n) + h(n)`
- `g(n)` — actual road distance from start to current node
- `h(n)` — haversine straight-line distance to goal
- Guarantees the **shortest path**

### Greedy Best-First Search (GBFS)
- Uses only `h(n)` — the haversine distance to the goal
- Does **not** account for actual distance travelled
- Faster in computation but may produce a **suboptimal route**

### Haversine Heuristic
The heuristic estimates the straight-line distance between two GPS coordinates using the haversine formula, accounting for Earth's curvature (radius = 6,371,000 m).

---

## 📦 Dependencies

| Package | Purpose |
|---|---|
| `osmnx` | Download and process OpenStreetMap road networks |
| `networkx` | Graph representation and traversal |
| `folium` | Interactive HTML map rendering |
| `geopy` | Geocoding — place names to coordinates (Nominatim) |
| `tkinter` | Desktop GUI |
| `heapq` | Priority queue for efficient pathfinding |
| `math` | Haversine and bearing calculations |
| `time` | Algorithm runtime measurement |
| `webbrowser` | Auto-open generated map in browser |
