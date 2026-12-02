from typing import List, Tuple

import numpy as np

from src.simulator.obstacle import CircularObstacle

Point = Tuple[float, float]  # position in metres

FREE = 0        # same values as a ROS 2 nav_msgs/OccupancyGrid
OCCUPIED = 100


class OccupancyGrid:
    """A map of the room, like ROS 2's nav_msgs/OccupancyGrid.

    data[row][col] is FREE or OCCUPIED, where row = y and col = x.
    origin is the world position of cell (0, 0), the bottom-left corner.
    """

    def __init__(self, data: np.ndarray, resolution: float, origin: Point):
        self.data = data
        self.resolution = resolution
        self.origin = origin
        self.height, self.width = data.shape

    def world_to_map(self, point: Point) -> Tuple[int, int]:
        col = round((point[0] - self.origin[0]) / self.resolution)
        row = round((point[1] - self.origin[1]) / self.resolution)
        return col, row

    def map_to_world(self, col: int, row: int) -> Point:
        return (self.origin[0] + col * self.resolution, self.origin[1] + row * self.resolution)

    def cell_positions(self) -> Tuple[np.ndarray, np.ndarray]:
        """X[row][col] and Y[row][col]: world coordinates of every cell."""
        xs = self.origin[0] + np.arange(self.width) * self.resolution
        ys = self.origin[1] + np.arange(self.height) * self.resolution
        return np.meshgrid(xs, ys)


def build_map(room_width: float, room_height: float, resolution: float,
              obstacles: List[CircularObstacle]) -> OccupancyGrid:
    """Static map of the room: only the obstacles themselves (the map server's job in ROS 2)."""
    width = int(room_width / resolution) + 1
    height = int(room_height / resolution) + 1
    grid = OccupancyGrid(np.full((height, width), FREE, dtype=np.int8),
                         resolution, (-room_width / 2, -room_height / 2))

    X, Y = grid.cell_positions()
    for obs in obstacles:
        grid.data[np.hypot(X - obs.x, Y - obs.y) <= obs.radius] = OCCUPIED
    return grid


def inflate(grid: OccupancyGrid, inflation_radius: float) -> OccupancyGrid:
    """Copy of the map where every occupied cell is grown by inflation_radius,
    like the inflation layer of Nav2's costmap. Each robot gets its own copy,
    with inflation_radius = its radius + a safety margin.
    """
    inflated = OccupancyGrid(grid.data.copy(), grid.resolution, grid.origin)
    X, Y = grid.cell_positions()
    for row, col in zip(*np.nonzero(grid.data == OCCUPIED)):
        x, y = grid.map_to_world(col, row)
        inflated.data[np.hypot(X - x, Y - y) <= inflation_radius] = OCCUPIED
    return inflated
