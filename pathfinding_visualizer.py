"""
=======================================================
  PATHFINDING VISUALIZER - BFS / DFS / DIJKSTRA
  AI in Action - Applied Programming Project
=======================================================
  HOW TO RUN:
    python pathfinding_visualizer.py

  LEGEND:
    S  = Start
    E  = End / Goal
    #  = Wall
    .  = Visited node
    *  = Final path
    (space) = Open cell
=======================================================
"""

import time
import heapq
import os
from collections import deque

# ── Try to enable colours; fall back gracefully on Windows/plain terminals ──
try:
    from colorama import init, Fore, Style
    init(autoreset=True)
    C = {
        "wall":    Fore.WHITE,
        "start":   Fore.GREEN  + Style.BRIGHT,
        "end":     Fore.RED    + Style.BRIGHT,
        "visited": Fore.CYAN,
        "path":    Fore.YELLOW + Style.BRIGHT,
        "empty":   Fore.WHITE,
        "reset":   Style.RESET_ALL,
        "title":   Fore.MAGENTA + Style.BRIGHT,
        "info":    Fore.BLUE,
        "ok":      Fore.GREEN,
        "warn":    Fore.YELLOW,
    }
    COLORS = True
except ImportError:
    C = {k: "" for k in ["wall","start","end","visited","path","empty","reset",
                          "title","info","ok","warn"]}
    COLORS = False


# ══════════════════════════════════════════════════════
#  MAZE DEFINITIONS
# ══════════════════════════════════════════════════════

MAZES = {
    "1": {
        "name": "Simple Maze (12x12)",
        "grid": [
            "############",
            "#S         #",
            "## ####### #",
            "#  #     # #",
            "## # ### # #",
            "#  # # # # #",
            "## # # # # #",
            "#    #   # #",
            "# ######### ",
            "#          E",
            "############",
        ],
    },
    "2": {
        "name": "Medium Maze (16x16)",
        "grid": [
            "################",
            "#S             #",
            "# ############ #",
            "# #          # #",
            "# # ######## # #",
            "# # #      # # #",
            "# # # #### # # #",
            "# # # #  # # # #",
            "# # # ## # # # #",
            "# # #    # # # #",
            "# # ###### # # #",
            "# #        # # #",
            "# ########## # #",
            "#            # #",
            "##############E#",
            "################",
        ],
    },
    "3": {
        "name": "Open Area (10x20)",
        "grid": [
            "####################",
            "#S                 #",
            "#  ###  ###  ###   #",
            "#  # #  # #  # #  #",
            "#     ##     ##   #",
            "#  #     #     #  #",
            "#  ##  ###  ###   #",
            "#                 #",
            "#   ########   ## #",
            "#                E#",
            "####################",
        ],
    },
}


# ══════════════════════════════════════════════════════
#  GRID UTILITIES
# ══════════════════════════════════════════════════════

def parse_grid(grid_lines):
    """Convert list-of-strings maze into a 2-D list of characters."""
    return [list(row) for row in grid_lines]


def find_cell(grid, char):
    """Search the grid and return the (row, col) position of a given character."""
    for r, row in enumerate(grid):
        for c, cell in enumerate(row):
            if cell == char:
                return (r, c)
    return None


def get_neighbors(grid, row, col):
    """Return walkable 4-directional neighbours (up, down, left, right)."""
    directions = [(-1,0),(1,0),(0,-1),(0,1)]
    neighbors = []
    rows, cols = len(grid), len(grid[0])
    for dr, dc in directions:
        nr, nc = row+dr, col+dc
        if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != '#':
            neighbors.append((nr, nc))
    return neighbors


def clear():
    """Clear the terminal screen."""
    os.system('cls' if os.name == 'nt' else 'clear')


def render(grid, visited=None, path=None, step=0, algo_name="", stats=None):
    """Print the maze to the terminal with colour coding."""
    clear()
    visited  = visited or set()
    path     = path    or []
    path_set = set(path)

    print(C["title"] + "=" * 52 + C["reset"])
    print(C["title"] + f"  PATHFINDING VISUALIZER  ──  {algo_name}" + C["reset"])
    print(C["title"] + "=" * 52 + C["reset"])
    print(C["info"] + f"  Step: {step}" + C["reset"])
    print()

    for r, row in enumerate(grid):
        line = "  "
        for c, cell in enumerate(row):
            pos = (r, c)
            if cell == 'S':
                line += C["start"]   + " S" + C["reset"]
            elif cell == 'E':
                line += C["end"]     + " E" + C["reset"]
            elif cell == '#':
                line += C["wall"]    + " █" + C["reset"]
            elif pos in path_set:
                line += C["path"]    + " *" + C["reset"]
            elif pos in visited:
                line += C["visited"] + " ." + C["reset"]
            else:
                line += "  "
        print(line)

    print()
    if stats:
        for k, v in stats.items():
            print(C["info"] + f"  {k}: " + C["ok"] + str(v) + C["reset"])

    print()
    print(C["warn"] + "  S=Start  E=Goal  █=Wall  .=Visited  *=Path" + C["reset"])
    print()


def reconstruct_path(came_from, start, end):
    """Backtrack from goal to start using the came_from dictionary."""
    path = []
    cur  = end
    while cur != start:
        path.append(cur)
        cur = came_from[cur]
    path.append(start)
    path.reverse()
    return path


# ══════════════════════════════════════════════════════
#  ALGORITHMS
# ══════════════════════════════════════════════════════

def bfs(grid, start, end, delay=0.05):
    """Breadth-First Search – guarantees shortest path on unweighted grids.
    Uses a FIFO queue; expands nodes layer by layer."""
    queue     = deque([start])
    came_from = {start: None}
    visited   = set()
    step      = 0

    while queue:
        cur = queue.popleft()       # always process the oldest node first
        if cur in visited:
            continue
        visited.add(cur)
        step += 1

        render(grid, visited, step=step, algo_name="BFS (Breadth-First Search)")
        time.sleep(delay)

        if cur == end:
            path = reconstruct_path(came_from, start, end)
            render(grid, visited, path, step, "BFS",
                   {"Nodes visited": len(visited),
                    "Path length":   len(path),
                    "Status":        "✔ Goal reached!"})
            return path, visited

        for nb in get_neighbors(grid, *cur):
            if nb not in came_from:
                came_from[nb] = cur
                queue.append(nb)

    render(grid, visited, step=step, algo_name="BFS",
           stats={"Status": "✘ No path found!"})
    return None, visited


def dfs(grid, start, end, delay=0.05):
    """Depth-First Search – fast but does NOT guarantee shortest path.
    Uses a LIFO stack; dives deep before backtracking."""
    stack     = [start]
    came_from = {start: None}
    visited   = set()
    step      = 0

    while stack:
        cur = stack.pop()           # always process the most recently added node
        if cur in visited:
            continue
        visited.add(cur)
        step += 1

        render(grid, visited, step=step, algo_name="DFS (Depth-First Search)")
        time.sleep(delay)

        if cur == end:
            path = reconstruct_path(came_from, start, end)
            render(grid, visited, path, step, "DFS",
                   {"Nodes visited": len(visited),
                    "Path length":   len(path),
                    "Status":        "✔ Goal reached!"})
            return path, visited

        for nb in get_neighbors(grid, *cur):
            if nb not in came_from:
                came_from[nb] = cur
                stack.append(nb)

    render(grid, visited, step=step, algo_name="DFS",
           stats={"Status": "✘ No path found!"})
    return None, visited


def dijkstra(grid, start, end, delay=0.05):
    """Dijkstra's Algorithm – guaranteed shortest path on weighted graphs.
    Uses a min-heap priority queue ordered by cumulative cost."""
    dist      = {start: 0}
    came_from = {start: None}
    visited   = set()
    pq        = [(0, start)]        # (cumulative cost, node)
    step      = 0

    while pq:
        cost, cur = heapq.heappop(pq)   # always expand the cheapest known node
        if cur in visited:
            continue
        visited.add(cur)
        step += 1

        render(grid, visited, step=step, algo_name="Dijkstra Shortest Path")
        time.sleep(delay)

        if cur == end:
            path = reconstruct_path(came_from, start, end)
            render(grid, visited, path, step, "Dijkstra",
                   {"Nodes visited": len(visited),
                    "Path length":   len(path),
                    "Total cost":    cost,
                    "Status":        "✔ Goal reached!"})
            return path, visited

        for nb in get_neighbors(grid, *cur):
            new_cost = cost + 1     # all edges have weight 1 in this maze
            if nb not in dist or new_cost < dist[nb]:
                dist[nb]      = new_cost
                came_from[nb] = cur
                heapq.heappush(pq, (new_cost, nb))

    render(grid, visited, step=step, algo_name="Dijkstra",
           stats={"Status": "✘ No path found!"})
    return None, visited


# ══════════════════════════════════════════════════════
#  MENUS & MAIN
# ══════════════════════════════════════════════════════

ALGO_MAP = {
    "1": ("BFS",      bfs),
    "2": ("DFS",      dfs),
    "3": ("Dijkstra", dijkstra),
}


def print_header():
    clear()
    print(C["title"] + """
╔══════════════════════════════════════════════════╗
║        PATHFINDING VISUALIZER  v1.0              ║
║   AI in Action - Search & Pathfinding Project    ║
╚══════════════════════════════════════════════════╝""" + C["reset"])
    print()


def choose_maze():
    print_header()
    print(C["info"] + "  Select a maze:" + C["reset"])
    for k, v in MAZES.items():
        print(f"  [{k}]  {v['name']}")
    print()
    while True:
        choice = input(C["warn"] + "  Your choice (1/2/3): " + C["reset"]).strip()
        if choice in MAZES:
            return MAZES[choice]
        print("  Invalid choice, please try again.")


def choose_algorithm():
    print()
    print(C["info"] + "  Select an algorithm:" + C["reset"])
    print("  [1]  BFS       – Breadth-First Search   (GUARANTEES shortest path)")
    print("  [2]  DFS       – Depth-First Search     (fast, but NOT shortest)")
    print("  [3]  Dijkstra  – Weighted shortest path  (generalised BFS)")
    print()
    while True:
        choice = input(C["warn"] + "  Your choice (1/2/3): " + C["reset"]).strip()
        if choice in ALGO_MAP:
            return ALGO_MAP[choice]
        print("  Invalid choice, please try again.")


def choose_speed():
    print()
    print(C["info"] + "  Animation speed:" + C["reset"])
    print("  [1]  Slow    (0.15s per step)")
    print("  [2]  Normal  (0.07s per step)")
    print("  [3]  Fast    (0.02s per step)")
    print("  [4]  Instant (0.00s per step)")
    speed_map = {"1": 0.15, "2": 0.07, "3": 0.02, "4": 0.00}
    while True:
        choice = input(C["warn"] + "  Your choice (1-4): " + C["reset"]).strip()
        if choice in speed_map:
            return speed_map[choice]
        print("  Invalid choice, please try again.")


def run_comparison(maze_data, delay):
    """Run all 3 algorithms on the same maze and display a comparison table."""
    results = {}
    for key, (name, func) in ALGO_MAP.items():
        grid  = parse_grid(maze_data["grid"])
        start = find_cell(grid, 'S')
        end   = find_cell(grid, 'E')
        path, visited = func(grid, start, end, delay)
        results[name] = {
            "Nodes visited": len(visited),
            "Path length":   len(path) if path else "None",
        }
        time.sleep(0.8)

    clear()
    print(C["title"] + "\n  ── COMPARISON TABLE ──\n" + C["reset"])
    header = f"  {'Algorithm':<12} {'Nodes Visited':<18} {'Path Length':<15}"
    print(C["info"] + header + C["reset"])
    print("  " + "─" * 44)
    for name, data in results.items():
        print(f"  {name:<12} {str(data['Nodes visited']):<18} {str(data['Path length']):<15}")
    print()
    print(C["warn"] + "  Note: BFS and Dijkstra always guarantee the shortest path.\n"
          "  DFS uses less memory but the path found may not be the shortest." + C["reset"])


def main():
    while True:
        print_header()

        maze_data = choose_maze()

        print()
        print(C["info"] + "  What would you like to do?" + C["reset"])
        print("  [1]  Run a single algorithm")
        print("  [2]  Compare all three algorithms")
        print("  [q]  Quit")
        mode = input(C["warn"] + "\n  Your choice: " + C["reset"]).strip().lower()

        if mode == 'q':
            print(C["ok"] + "\n  Goodbye!\n" + C["reset"])
            break

        delay = choose_speed()

        if mode == "1":
            algo_name, algo_func = choose_algorithm()
            print(C["ok"] + f"\n  Starting {algo_name}..." + C["reset"])
            time.sleep(0.5)
            grid  = parse_grid(maze_data["grid"])
            start = find_cell(grid, 'S')
            end   = find_cell(grid, 'E')
            algo_func(grid, start, end, delay)

        elif mode == "2":
            print(C["ok"] + "\n  Running all algorithms in sequence..." + C["reset"])
            time.sleep(0.5)
            run_comparison(maze_data, delay)

        print()
        again = input(C["warn"] + "  Run again? (y/n): " + C["reset"]).strip().lower()
        if again != 'y':
            print(C["ok"] + "\n  Goodbye!\n" + C["reset"])
            break


if __name__ == "__main__":
    main()
