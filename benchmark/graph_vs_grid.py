"""Compare A* on the sparse waypoint graph with A* on the full occupancy grid.

Builds a random perfect maze (recursive backtracker), takes the junction and
dead-end cells as graph waypoints, and times both planners from start to goal.

    python benchmark/graph_vs_grid.py --size 25 --runs 30
"""
import argparse
import heapq
import random
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "maze_solver"))
from maze_solver.topo_graph import TopoGraph  # noqa: E402


def make_maze(n, seed):
    """Grid of (2n+1)^2 cells, 1 = wall, 0 = free."""
    rnd = random.Random(seed)
    size = 2 * n + 1
    g = [[1] * size for _ in range(size)]
    stack, seen = [(0, 0)], {(0, 0)}
    g[1][1] = 0
    while stack:
        x, y = stack[-1]
        nbs = [(x + dx, y + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
               if 0 <= x + dx < n and 0 <= y + dy < n and (x + dx, y + dy) not in seen]
        if not nbs:
            stack.pop()
            continue
        nx, ny = rnd.choice(nbs)
        g[2 * y + 1 + (ny - y)][2 * x + 1 + (nx - x)] = 0
        g[2 * ny + 1][2 * nx + 1] = 0
        seen.add((nx, ny))
        stack.append((nx, ny))
    return g


def grid_astar(g, start, goal):
    h = lambda p: abs(p[0] - goal[0]) + abs(p[1] - goal[1])
    open_set, best, expanded = [(h(start), 0, start)], {start: 0}, 0
    while open_set:
        _, c, cur = heapq.heappop(open_set)
        if c > best[cur]:
            continue
        expanded += 1
        if cur == goal:
            return c, expanded
        x, y = cur
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if g[ny][nx] == 0 and c + 1 < best.get((nx, ny), 1e9):
                best[(nx, ny)] = c + 1
                heapq.heappush(open_set, (c + 1 + h((nx, ny)), c + 1, (nx, ny)))
    return None, expanded


def build_graph(g, start, goal):
    """Waypoints = junctions, dead ends, corners, start and goal. Edges follow corridors."""
    def free_nbs(x, y):
        return [(x + dx, y + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)) if g[y + dy][x + dx] == 0]

    def is_waypoint(p):
        nbs = free_nbs(*p)
        straight = len(nbs) == 2 and (nbs[0][0] == nbs[1][0] or nbs[0][1] == nbs[1][1])
        return p in (start, goal) or not straight

    tg, index = TopoGraph(merge_radius=0.0), {}
    cells = [(x, y) for y in range(len(g)) for x in range(len(g)) if g[y][x] == 0]
    for p in cells:
        if is_waypoint(p):
            index[p] = tg.add_node(*p)
    for p, i in index.items():  # walk each corridor to the next waypoint
        for nb in free_nbs(*p):
            prev, cur = p, nb
            while cur not in index:
                prev, cur = cur, next(q for q in free_nbs(*cur) if q != prev)
            tg.connect(i, index[cur])
    return tg, index


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", type=int, default=25)
    ap.add_argument("--runs", type=int, default=30)
    args = ap.parse_args()
    grid_t, graph_t, cells, nodes = [], [], [], []
    for seed in range(args.runs):
        g = make_maze(args.size, seed)
        start, goal = (1, 1), (2 * args.size - 1, 2 * args.size - 1)
        t = time.perf_counter(); _, expanded = grid_astar(g, start, goal); grid_t.append(time.perf_counter() - t)
        tg, idx = build_graph(g, start, goal)
        t = time.perf_counter(); path = tg.astar(idx[start], idx[goal]); graph_t.append(time.perf_counter() - t)
        assert path is not None
        cells.append(sum(row.count(0) for row in g)); nodes.append(len(tg.nodes))
    ms = lambda xs: f"{statistics.mean(xs) * 1e3:.3f} ± {statistics.stdev(xs) * 1e3:.3f} ms"
    print(f"{args.runs} random {args.size}x{args.size} mazes")
    print(f"  grid A*  : {ms(grid_t)}  over {statistics.mean(cells):.0f} free cells")
    print(f"  graph A* : {ms(graph_t)}  over {statistics.mean(nodes):.0f} waypoint nodes")
    print(f"  speed-up : {statistics.mean(grid_t) / statistics.mean(graph_t):.1f}x")


if __name__ == "__main__":
    main()
