# Pathfinding Visualizer (BFS, DFS, Dijkstra)

This project is a terminal-based application that demonstrates how different search algorithms solve a maze problem. It visualizes the step-by-step process of finding a path from a start point (S) to a goal point (E).

## Features

* Implements **BFS**, **DFS**, and **Dijkstra’s Algorithm**
* Real-time step-by-step visualization
* Multiple maze options
* Algorithm comparison mode (nodes visited & path length)

## Algorithms

* **BFS (Breadth-First Search):** Guarantees shortest path in unweighted graphs
* **DFS (Depth-First Search):** Explores deeply, not always optimal
* **Dijkstra:** Finds shortest path using cost-based expansion

## How to Run

```bash
python pathfinding_visualizer.py
```

## Controls

* Select a maze
* Choose an algorithm or comparison mode
* Adjust animation speed

## Output

* `.` → visited nodes
* `*` → final path
* `#` → walls
* `S` → start
* `E` → goal

## Purpose

This project bridges theoretical AI search algorithms with practical implementation and visualization.
