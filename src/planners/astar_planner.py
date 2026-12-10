import math
from typing import List

import numpy as np
from pathfinding.core.diagonal_movement import DiagonalMovement
from pathfinding.core.grid import Grid
from pathfinding.finder.a_star import AStarFinder

from src.mapping.occupancy_grid import FREE, OccupancyGrid, Point
from src.planners.base_planner import BasePlanner

SPACING = 0.2   # metres between two path points


class AStarPlanner(BasePlanner):
    """Global planner: A* on an inflated occupancy grid, like Nav2's planner server.

    On a real robot, this whole class is replaced by a call to Nav2 (BasicNavigator.getPath).
    """

    def __init__(self, robot_id: int, costmap: OccupancyGrid):
        super().__init__(robot_id)
        self.costmap = costmap   # already inflated for this robot
        # diagonal moves allowed, but never squeezing between two blocked cells
        self.finder = AStarFinder(diagonal_movement=DiagonalMovement.only_when_no_obstacle)

    def plan(self, start: Point, goal: Point) -> List[Point]:
        # the library wants 1 = walkable, 0 = blocked
        walkable = (self.costmap.data == FREE).astype(int)
        grid = Grid(matrix=walkable)

        start_col, start_row = self.costmap.world_to_map(start)
        goal_col, goal_row = self.costmap.world_to_map(goal)
        nodes, _ = self.finder.find_path(grid.node(start_col, start_row),
                                         grid.node(goal_col, goal_row), grid)

        path = [self.costmap.map_to_world(n.x, n.y) for n in nodes]
        path[0] = start   # exact start and goal instead of the snapped grid points
        path[-1] = goal
        return self.respace(self.straighten(path))

    def is_clear(self, a: Point, b: Point) -> bool:
        """True if the straight line from a to b crosses no occupied cell."""
        count = math.ceil(math.dist(a, b) / (self.costmap.resolution / 4)) + 1
        for point in np.linspace(a, b, count):
            col, row = self.costmap.world_to_map(point)
            if self.costmap.data[row, col] != FREE:
                return False
        return True

    def straighten(self, path: List[Point]) -> List[Point]:
        """Keep only the corners: from each kept point, jump to the farthest point in a clear line."""
        corners = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.is_clear(path[i], path[j]):
                j -= 1
            corners.append(path[j])
            i = j
        return corners

    def respace(self, corners: List[Point]) -> List[Point]:
        """Put a point about every SPACING metres along the lines between the corners."""
        path = []
        for a, b in zip(corners, corners[1:]):
            count = math.ceil(math.dist(a, b) / SPACING)
            path.extend((float(x), float(y)) for x, y in np.linspace(a, b, count, endpoint=False))
        path.append(corners[-1])
        return path
