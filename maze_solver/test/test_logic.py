import math

import numpy as np

from maze_solver.goal_detector import detect_goal
from maze_solver.junction_detector import is_junction, open_directions
from maze_solver.topo_graph import OccupancyGrid, TopoGraph, bresenham
from maze_solver.wall_follower import PDWallFollower, sector_min

N = 360
INC = 2 * math.pi / N


def scan(front=3.0, left=3.0, back=3.0, right=3.0):
    """Synthetic 360-beam scan, beam 0 = front, counter-clockwise."""
    r = []
    for i in range(N):
        deg = (i + 180) % 360 - 180
        if abs(deg) <= 45:
            r.append(front)
        elif 45 < deg <= 135:
            r.append(left)
        elif -135 <= deg < -45:
            r.append(right)
        else:
            r.append(back)
    return r


def test_sector_min_picks_right_side():
    assert sector_min(scan(right=0.4), 0.0, INC, -90, 30) == 0.4


def test_pd_turns_away_when_too_close_and_rotates_when_blocked():
    pd = PDWallFollower()
    _, ang = pd.compute(front=2.0, right=0.2, dt=0.1)
    assert ang > 0  # too close to right wall -> turn left
    lin, ang = pd.compute(front=0.2, right=0.35, dt=0.1)
    assert lin == 0.0 and ang > 0


def test_corridor_is_not_junction_but_t_junction_is():
    corridor = scan(left=0.4, right=0.4)
    assert not is_junction(corridor, 0.0, INC)
    t_junction = scan(front=0.4)
    assert open_directions(t_junction, 0.0, INC) == {"front": False, "left": True, "back": True, "right": True}
    assert is_junction(t_junction, 0.0, INC)


def test_bresenham_endpoints():
    cells = bresenham(0, 0, 4, 2)
    assert cells[0] == (0, 0) and cells[-1] == (4, 2)


def _grid_with_wall():
    w = h = 20
    data = [0] * (w * h)
    for y in range(0, 15):  # wall at x=10 with a gap at the top
        data[y * w + 10] = 100
    return OccupancyGrid(data, w, h, resolution=0.1)


def test_line_of_sight_blocked_by_wall():
    g = _grid_with_wall()
    assert not g.line_of_sight((0.5, 0.5), (1.5, 0.5))
    assert g.line_of_sight((0.5, 1.7), (1.5, 1.7))


def test_astar_goes_around_wall():
    grid = _grid_with_wall()
    tg = TopoGraph()
    a = tg.add_node(0.5, 0.5)
    b = tg.add_node(0.5, 1.7)
    c = tg.add_node(1.5, 1.7)
    d = tg.add_node(1.5, 0.5)
    tg.rebuild_edges(grid)
    assert tg.astar(a, d) == [a, b, c, d]


def test_add_node_merges_nearby_waypoints():
    tg = TopoGraph(merge_radius=0.3)
    assert tg.add_node(1.0, 1.0) == tg.add_node(1.1, 1.0)


def test_goal_detector_finds_blue_marker_on_right():
    img = np.full((240, 320, 3), 255, np.uint8)
    img[100:160, 240:300] = (255, 0, 0)  # pure blue in BGR
    goal = detect_goal(img)
    assert goal is not None and goal["offset"] > 0.5
    assert detect_goal(np.full((240, 320, 3), 255, np.uint8)) is None
