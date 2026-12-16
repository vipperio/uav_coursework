import pytest

from uav_mission.core.grid_map import GridMap
from uav_mission.core.map_export import map_from_pgm, map_metadata, map_to_pgm


def test_round_trip():
    grid_map = GridMap(3, 2, 0.05, -1.0, 2.0, [0, 100, -1, 70, 10, -1], 65)
    data = map_to_pgm(grid_map)
    assert data.startswith(b'P5\n3 2\n255\n')
    assert data[-6:] == bytes([0, 254, 205, 254, 0, 205])  # top row (y largest) first
    metadata = map_metadata(grid_map, 'map.pgm')
    assert metadata['origin'] == [-1.0, 2.0, 0.0] and metadata['image'] == 'map.pgm'
    restored = map_from_pgm(data, metadata)
    assert restored.values.ravel().tolist() == [0, 100, -1, 100, 0, -1]
    assert (restored.origin_x, restored.resolution) == (-1.0, 0.05)


def test_not_a_pgm():
    with pytest.raises(ValueError):
        map_from_pgm(b'P2\n1 1\n255\n0', {'origin': [0, 0, 0], 'resolution': 1.0})
