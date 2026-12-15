"""Sparse topological graph and A* search.

Waypoints discovered during exploration are graph nodes. Two nodes are
connected when the straight line between them is free in the SLAM occupancy
grid (Bresenham line-of-sight check). A* then runs on this small graph
instead of on every grid cell.
"""
import heapq
import math


def bresenham(x0, y0, x1, y1):
    """Grid cells on the line from (x0, y0) to (x1, y1)."""
    cells = []
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx + dy
    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            return cells
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


class OccupancyGrid:
    """Minimal wrapper around a nav_msgs/OccupancyGrid-style array (row-major, -1 unknown, 0..100 occupied)."""

    def __init__(self, data, width, height, resolution, origin_x=0.0, origin_y=0.0, occ_thresh=50):
        self.data, self.width, self.height = data, width, height
        self.resolution, self.origin = resolution, (origin_x, origin_y)
        self.occ_thresh = occ_thresh

    def world_to_cell(self, x, y):
        return (int((x - self.origin[0]) / self.resolution), int((y - self.origin[1]) / self.resolution))

    def is_free(self, cx, cy):
        if not (0 <= cx < self.width and 0 <= cy < self.height):
            return False
        v = self.data[cy * self.width + cx]
        return 0 <= v < self.occ_thresh

    def line_of_sight(self, p, q):
        (x0, y0), (x1, y1) = self.world_to_cell(*p), self.world_to_cell(*q)
        return all(self.is_free(cx, cy) for cx, cy in bresenham(x0, y0, x1, y1))


class TopoGraph:
    def __init__(self, merge_radius=0.3):
        self.nodes = []          # list of (x, y)
        self.edges = {}          # node index -> set of neighbour indices
        self.merge_radius = merge_radius

    def add_node(self, x, y):
        """Add a waypoint, or return the existing one if it is within merge_radius."""
        for i, (nx, ny) in enumerate(self.nodes):
            if math.hypot(nx - x, ny - y) < self.merge_radius:
                return i
        self.nodes.append((x, y))
        self.edges[len(self.nodes) - 1] = set()
        return len(self.nodes) - 1

    def connect(self, i, j):
        self.edges[i].add(j)
        self.edges[j].add(i)

    def rebuild_edges(self, grid, max_edge=3.0):
        """Connect every pair of nodes that see each other in the occupancy grid."""
        for i in self.edges:
            self.edges[i].clear()
        for i in range(len(self.nodes)):
            for j in range(i + 1, len(self.nodes)):
                if self.dist(i, j) <= max_edge and grid.line_of_sight(self.nodes[i], self.nodes[j]):
                    self.connect(i, j)

    def dist(self, i, j):
        (x0, y0), (x1, y1) = self.nodes[i], self.nodes[j]
        return math.hypot(x1 - x0, y1 - y0)

    def nearest(self, x, y):
        return min(range(len(self.nodes)), key=lambda i: math.hypot(self.nodes[i][0] - x, self.nodes[i][1] - y))

    def astar(self, start, goal):
        """A* with Euclidean distance as cost and admissible heuristic. Returns node indices or None."""
        open_set = [(self.dist(start, goal), 0.0, start)]
        came_from, g = {start: None}, {start: 0.0}
        while open_set:
            _, cost, cur = heapq.heappop(open_set)
            if cur == goal:
                path = []
                while cur is not None:
                    path.append(cur)
                    cur = came_from[cur]
                return path[::-1]
            if cost > g[cur]:
                continue  # stale queue entry
            for nb in self.edges[cur]:
                new_cost = g[cur] + self.dist(cur, nb)
                if new_cost < g.get(nb, float("inf")):
                    g[nb], came_from[nb] = new_cost, cur
                    heapq.heappush(open_set, (new_cost + self.dist(nb, goal), new_cost, nb))
        return None
