import math

from core.exploration.voxel_config import VoxelConfig
from core.planning.execution_safety import TRACKING_MARGIN
from tools.flight.scene_bundle import align_launch_bounds
from tools.scenarios.depot07 import south_map_bound


def test_south_wall_cell_ends_at_launch_clearance():
    grid = VoxelConfig()
    start_y, floor_edge = -5.96, -7.14
    origin = south_map_bound(floor_edge, start_y, grid)
    assert floor_edge <= origin < floor_edge + grid.resolution

    def cell(y):
        return math.floor((y - origin) / grid.resolution)

    # Reprojected south-wall return from the failed launch at 52.128 s.
    wall = cell(-6.8396)
    assert cell(start_y) - wall > math.ceil(grid.clearance / grid.resolution)
    hover_edge = start_y - TRACKING_MARGIN - grid.clearance
    assert math.isclose(origin + (wall + 1) * grid.resolution, hover_edge)
    assert cell(hover_edge + .001) > wall


def test_align_launch_bounds_protects_hover_edge_without_clipping_room():
    grid = VoxelConfig()
    bounds = [[-5.0, -4.0, 0.0], [5.0, 4.0, 4.0]]
    start = [4.10, -3.10, 2.0]
    aligned = align_launch_bounds(bounds, start, grid)
    assert aligned[0][0] <= bounds[0][0] and aligned[0][1] <= bounds[0][1]
    assert aligned[1] == bounds[1]
    # North/east wall just outside +0.85 m hover envelope sits past an exact cell face.
    east_edge = start[0] + TRACKING_MARGIN + grid.clearance
    assert math.isclose((east_edge - aligned[0][0]) / grid.resolution,
                        round((east_edge - aligned[0][0]) / grid.resolution))
    # South wall just outside -0.85 m hover envelope ends cleanly at a cell face.
    south_edge = start[1] - TRACKING_MARGIN - grid.clearance
    assert math.isclose((south_edge - aligned[0][1]) / grid.resolution,
                        round((south_edge - aligned[0][1]) / grid.resolution))
