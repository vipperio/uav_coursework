import math
from types import SimpleNamespace

import pytest

from uav_mission.core.frames import quaternion_from_yaw
from uav_mission.core.grid_map import GridMap

from conftest import map_from_ascii


def make_message(width=3, height=2, resolution=0.5, origin=(-1.0, 2.0), yaw=0.0, data=None):
    qx, qy, qz, qw = quaternion_from_yaw(yaw)
    origin_pose = SimpleNamespace(
        position=SimpleNamespace(x=origin[0], y=origin[1], z=0.0),
        orientation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw))
    info = SimpleNamespace(width=width, height=height, resolution=resolution,
                           origin=origin_pose)
    return SimpleNamespace(info=info, data=data or [0, 100, -1, 50, 65, 0])


def test_from_occupancy_grid_reads_geometry_and_values():
    grid = GridMap.from_occupancy_grid(make_message(), occupied_threshold=65)
    assert (grid.width, grid.height, grid.resolution) == (3, 2, 0.5)
    assert (grid.origin_x, grid.origin_y) == (-1.0, 2.0)
    assert grid.values.tolist() == [[0, 100, -1], [50, 65, 0]]


def test_rotated_origin_is_rejected():
    with pytest.raises(ValueError, match='Rotated'):
        GridMap.from_occupancy_grid(make_message(yaw=0.3), occupied_threshold=65)


@pytest.mark.parametrize('kwargs, message', [
    (dict(width=0), 'width and height'),
    (dict(height=-1), 'width and height'),
    (dict(resolution=0.0), 'resolution'),
    (dict(occupied_threshold=0), 'threshold'),
    (dict(occupied_threshold=101), 'threshold'),
    (dict(values=[0, 0, 0]), 'Expected 4'),
])
def test_invalid_construction(kwargs, message):
    arguments = dict(width=2, height=2, resolution=1.0, origin_x=0.0, origin_y=0.0,
                     values=[0, 0, 0, 0], occupied_threshold=65)
    arguments.update(kwargs)
    with pytest.raises(ValueError, match=message):
        GridMap(**arguments)


@pytest.mark.parametrize('point, cell', [
    ((-1.0, 2.0), (0, 0)),        # exactly on the origin
    ((-0.51, 2.49), (0, 0)),
    ((-0.5, 2.5), (1, 1)),        # boundary belongs to the next cell (floor)
    ((0.49, 2.99), (1, 2)),
    ((-1.01, 1.99), (-1, -1)),    # floor, not truncation, for negative offsets
])
def test_world_to_cell_formulas_5_6(point, cell):
    grid = GridMap.from_occupancy_grid(make_message(), occupied_threshold=65)
    assert grid.world_to_cell(*point) == cell


def test_cell_to_world_returns_centre_and_round_trips():
    grid = GridMap.from_occupancy_grid(make_message(), occupied_threshold=65)
    assert grid.cell_to_world((1, 2)) == pytest.approx((0.25, 2.75))
    for row in range(grid.height):
        for col in range(grid.width):
            assert grid.world_to_cell(*grid.cell_to_world((row, col))) == (row, col)


def test_cell_classification():
    grid = GridMap.from_occupancy_grid(make_message(), occupied_threshold=65)
    assert grid.is_free((0, 0)) and grid.is_free((1, 0))       # 0 and 50 are below 65
    assert grid.is_occupied((0, 1)) and grid.is_occupied((1, 1))  # 100 and exactly 65
    assert grid.is_unknown((0, 2)) and not grid.is_free((0, 2))
    assert not grid.is_occupied((0, 2))
    assert grid.is_occupied((5, 5)) and not grid.is_free((5, 5)) and not grid.is_unknown((5, 5))
    assert grid.occupied_mask().sum() == 2
    assert grid.unknown_mask().sum() == 1


def test_contains_and_values_are_read_only():
    grid = map_from_ascii('..\n..')
    assert grid.contains((1, 1)) and not grid.contains((2, 0)) and not grid.contains((0, -1))
    with pytest.raises(ValueError):
        grid.values[0, 0] = 5


def test_ascii_helper_puts_first_line_on_top():
    grid = map_from_ascii('#.\n..')
    assert grid.is_occupied((1, 0)) and grid.is_free((0, 0))
    assert math.isclose(grid.resolution, 1.0)


def test_with_marked_obstacles_returns_new_map_and_ignores_outside_points():
    grid = GridMap(3, 2, 1.0, 0.0, 0.0, [0] * 6, 65)
    marked = grid.with_marked_obstacles([(0.5, 0.5), (2.9, 1.2), (10.0, 10.0), (-1.0, 0.0)])
    assert marked.is_occupied((0, 0)) and marked.is_occupied((1, 2))
    assert marked.is_free((0, 1))
    assert grid.is_free((0, 0))
    assert marked.resolution == grid.resolution and marked.occupied_threshold == 65
