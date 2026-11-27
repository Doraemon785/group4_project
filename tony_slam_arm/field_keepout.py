"""Publish vision-derived bowl masks for Nav2's native KeepoutFilter."""
import numpy as np
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

from tony_slam_traffic.common import latched, publish_json


def rasterize(regions, resolution, padding, minimum_shape):
    """Use unknown outside disks so the filter cannot open unknown SLAM cells."""
    centers = np.array([region['position'][:2] for region in regions])
    radii = np.array([region['radius'] + padding for region in regions])
    if len(centers):
        low = np.floor(np.min(centers - radii[:, None], axis=0) / resolution).astype(int) - 1
        high = np.ceil(np.max(centers + radii[:, None], axis=0) / resolution).astype(int) + 1
        width, height = np.maximum(high - low, minimum_shape)
    else:
        low = np.array([0, 0])
        width, height = minimum_shape
    x = (low[0] + np.arange(width) + .5) * resolution
    y = (low[1] + np.arange(height) + .5) * resolution
    mask = np.full((height, width), -1, dtype=np.int8)
    for (cx, cy), radius in zip(centers, radii):
        mask[(y[:, None] - cy)**2 + (x - cx)**2 <= radius**2] = 100
    return low * resolution, mask


class FieldKeepout:
    def __init__(self, node, config):
        self.node = node
        self.resolution = config['keepout']['resolution']
        self.nominal_radius = config['bowl']['diameter'] / 2
        self.envelope_radius = None
        self.regions = {}
        self.last_masks = {}
        self.sources = {}
        self.status = node.create_publisher(String, '/course/keepout/regions', latched())
        for name, padding in [('global', config['keepout']['global_clearance']), ('local', 0.)]:
            topic = f'/course/keepout/{name}'
            info = node.create_publisher(CostmapFilterInfo, topic + '/info', latched())
            mask = node.create_publisher(OccupancyGrid, topic + '/mask', latched())
            self.sources[name] = (info, mask, padding)
            info.publish(CostmapFilterInfo(type=0, filter_mask_topic=topic + '/mask',
                                           base=0., multiplier=1.))
        self.publish_masks(None)

    def update(self, bowl, stamp, station, grid):
        position = np.asarray(bowl['position'][:2])
        nearby = sorted((np.linalg.norm(position - region['position'][:2]), name)
                        for name, region in self.regions.items())
        if nearby and nearby[0][0] < .25:
            station = nearby[0][1]
        if station is None or stamp <= self.regions.get(station, {}).get('stamp', -1.):
            return
        self.regions[station] = dict(position=bowl['position'], stamp=stamp,
                                     radius=max(self.nominal_radius, bowl['radius']))
        self.publish_masks(grid)
        publish_json(self.status, self.regions)

    def update_envelope(self, radius, grid):
        if radius != self.envelope_radius:
            self.envelope_radius = radius
            if self.regions:
                self.publish_masks(grid, global_only=True)

    def publish_masks(self, grid, *, global_only=False):
        # Humble requests a refresh using the mask's width and height in costmap
        # indices. Cover the full costmaps so moved disks do not leave old cells.
        floor = (int(np.ceil(3. / self.resolution)),) * 2
        shape = tuple(np.maximum(floor, grid.grid.shape[::-1])) if grid is not None else floor
        for name, (_, publisher, padding) in self.sources.items():
            if name == 'global' and self.regions:
                if self.envelope_radius is None:
                    continue  # The first measured outline will publish the pending regions.
                padding += self.envelope_radius
            elif global_only:
                continue
            origin, data = rasterize(self.regions.values(), self.resolution, padding, shape)
            key = (*origin, data.shape, data.tobytes())
            if self.last_masks.get(name) == key:
                continue
            msg = OccupancyGrid()
            msg.header.frame_id = 'odom'
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.info.resolution = self.resolution
            msg.info.height, msg.info.width = data.shape
            msg.info.origin.position.x, msg.info.origin.position.y = map(float, origin)
            msg.info.origin.orientation.w = 1.
            msg.data = data.ravel().tolist()
            publisher.publish(msg)
            self.last_masks[name] = key
