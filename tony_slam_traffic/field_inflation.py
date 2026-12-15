"""Compose two stock Nav2 inflation layers on the surveyed global grid."""
from ctypes import c_float
from pathlib import Path

import cv2
import numpy as np
import yaml


def configure_field_inflation(grid, root, cache):
    """Build a registered block-only map and insert its layers before the field."""
    root, cache = Path(root), Path(cache)
    cfg = yaml.safe_load((root / 'config/field/real_inflation.yaml').read_text())
    meta = yaml.safe_load((root / 'maps/real_field.yaml').read_text())
    original = cv2.imread(str(root / 'maps' / meta['image']), cv2.IMREAD_GRAYSCALE)
    if original is None:
        raise ValueError('Cannot read surveyed field map')
    # Preserve unknown pixels, including the space outside the surveyed field.
    blocks = np.where(original == 205, 205, 254).astype(np.uint8)
    for x, y, width, height in cfg['block_regions']:
        region = original[y:y+height, x:x+width]
        if region.shape != (height, width) or not np.any(region == 0):
            raise ValueError('Block bounds do not match the surveyed PGM')
        blocks[y:y+height, x:x+width] = region
    meta['image'] = 'field_blocks.pgm'
    if not cv2.imwrite(str(cache / meta['image']), blocks):
        raise OSError('Cannot write surveyed block mask')
    mask = cache / 'field_blocks.yaml'
    mask.write_text(yaml.safe_dump(meta))

    # StaticLayer gets float32 resolution. Avoid ceil(0.20 / float32(0.04)) == 6.
    cell = meta['resolution']
    def radius(metres):
        return metres / cell * min(cell, c_float(cell).value)

    grid['use_maximum'] = True
    grid['blocks'] = dict(grid['static_layer'], map_topic='/field_blocks',
                          subscribe_to_updates=False, footprint_clearing_enabled=False)
    grid['inflation_layer']['inflation_radius'] = radius(cfg['wall_radius'])
    grid['block_inflation'] = dict(grid['inflation_layer'], inflation_radius=radius(cfg['block_radius']))
    # InflationLayer seeds only lethal cells. The second pass cannot re-inflate
    # the first pass's gradient. Keep envelope, laser and keepout downstream.
    index = grid['plugins'].index('static_layer')
    grid['plugins'][index:index] = ['blocks', 'block_inflation']
    return mask
