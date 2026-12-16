"""Shared test helpers: build maps from ASCII pictures."""

import os
import sys

import pytest

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, PACKAGE_ROOT)

from uav_mission.core.grid_map import GridMap  # noqa: E402
from uav_mission.core.traversability import TraversabilityGrid  # noqa: E402

OCCUPIED_THRESHOLD = 65
SYMBOL_VALUES = {'.': 0, '#': 100, '?': -1}


def map_from_ascii(picture, resolution=1.0, origin=(0.0, 0.0)):
    """First text line is the top row (highest y); '.' free, '#' occupied, '?' unknown."""
    lines = [line.strip() for line in picture.strip().splitlines()]
    rows = list(reversed(lines))
    values = [SYMBOL_VALUES[symbol] for row in rows for symbol in row]
    return GridMap(len(rows[0]), len(rows), resolution, origin[0], origin[1], values,
                   OCCUPIED_THRESHOLD)


def grid_from_ascii(picture, safety_margin=0.0, allow_unknown=True, unknown_cost=1.0,
                    resolution=1.0):
    """Planning grid without inflation unless a margin is given."""
    return TraversabilityGrid.from_map(map_from_ascii(picture, resolution), safety_margin,
                                       allow_unknown, unknown_cost)


@pytest.fixture
def config_dir():
    """Directory with the package configuration files."""
    return os.path.join(PACKAGE_ROOT, 'config')
