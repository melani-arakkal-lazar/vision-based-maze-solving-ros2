"""Detect corridor junctions from a LiDAR scan.

A junction is a place where more than two directions are open (ranges jump
from 'wall' to 'open'). Those discontinuities become nodes of the topological
graph, so the planner only needs a handful of nodes instead of a full grid.
"""
from .wall_follower import sector_min


def open_directions(ranges, angle_min, angle_increment, open_thresh=0.9):
    """Return which of front/left/back/right are open (no wall within open_thresh)."""
    dirs = {"front": 0, "left": 90, "back": 180, "right": -90}
    return {
        name: sector_min(ranges, angle_min, angle_increment, deg, 30) > open_thresh
        for name, deg in dirs.items()
    }


def is_junction(ranges, angle_min, angle_increment, open_thresh=0.9):
    """True when three or more directions are open (T-junction, crossing) or it is a dead end."""
    n_open = sum(open_directions(ranges, angle_min, angle_increment, open_thresh).values())
    return n_open >= 3 or n_open == 1
