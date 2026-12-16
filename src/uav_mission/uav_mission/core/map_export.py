"""Occupancy map to files in the map_server format (map.pgm + map.yaml), and back.

Pixel values (trinary, map_server convention): occupied 0, free 254, unknown 205; the
first image row is the top of the map (largest y).
"""

from typing import Any, Dict, Tuple

import numpy as np

from .grid_map import GridMap

OCCUPIED_PIXEL = 0
FREE_PIXEL = 254
UNKNOWN_PIXEL = 205
OCCUPIED_VALUE = 100


def map_to_pgm(grid_map: GridMap) -> bytes:
    """Binary PGM (P5) image of the map."""
    pixels = np.full(grid_map.values.shape, FREE_PIXEL, dtype=np.uint8)
    pixels[grid_map.unknown_mask()] = UNKNOWN_PIXEL
    pixels[grid_map.occupied_mask()] = OCCUPIED_PIXEL
    header = f'P5\n{grid_map.width} {grid_map.height}\n255\n'.encode('ascii')
    return header + np.flipud(pixels).tobytes()


def map_metadata(grid_map: GridMap, image_name: str) -> Dict[str, Any]:
    """Content of map.yaml."""
    return {'image': image_name, 'mode': 'trinary', 'resolution': grid_map.resolution,
            'origin': [grid_map.origin_x, grid_map.origin_y, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25}


def map_from_pgm(data: bytes, metadata: Dict[str, Any]) -> GridMap:
    """Inverse of map_to_pgm (values 100 / 0 / -1)."""
    parts = data.split(b'\n', 3)
    if parts[0] != b'P5' or len(parts) < 4:
        raise ValueError('not a binary PGM image')
    width, height = (int(value) for value in parts[1].split())
    pixels = np.flipud(np.frombuffer(parts[3], dtype=np.uint8).reshape(height, width))
    values = np.zeros(pixels.shape, dtype=np.int16)
    values[pixels == UNKNOWN_PIXEL] = -1
    values[pixels == OCCUPIED_PIXEL] = OCCUPIED_VALUE
    origin: Tuple[float, float] = tuple(metadata['origin'][:2])
    return GridMap(width, height, float(metadata['resolution']), origin[0], origin[1],
                   values.ravel().tolist(), OCCUPIED_VALUE)
