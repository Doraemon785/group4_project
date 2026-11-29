"""Short differential-drive exits from a forbidden global center cell."""
import math

import numpy as np
from scipy.ndimage import label

from .footprint import swept_free


def center_cost(costmap, position):
    x, y = costmap.cells(position)[0]
    if 0 <= y < costmap.costs.shape[0] and 0 <= x < costmap.costs.shape[1]:
        return int(costmap.costs[y, x])
    return 255


def safe_motion(grids_and_poses, outline, turn, travel):
    for grid, position, heading in grids_and_poses:
        contacts = {}
        if not swept_free(grid, outline, position, heading, (), turn=turn, padding=.006,
                          recovery_contacts=contacts):
            return False
        if not swept_free(grid, outline, position, heading + turn, (), travel=travel, padding=.006,
                          recovery_contacts=contacts):
            return False
    return True


def find_exit(costmap, grids_and_poses, outline, goal=None):
    """Rank cell centers and straight exits by wheel travel; verify both complete sweeps."""
    _, start, heading = grids_and_poses[0]  # map; second grid is in odom
    if center_cost(costmap, start) not in (253, 254):
        return None
    radius = np.linalg.norm(outline, axis=1).max()
    # A local escape is limited to one vehicle length, not a second global route.
    reach = 2 * radius
    resolution = costmap.resolution
    ys, xs = np.nonzero(costmap.costs < 253)
    centers = costmap.origin + (np.column_stack([xs, ys]) + .5) * resolution
    candidates = list(centers[np.linalg.norm(centers - start, axis=1) <= reach])
    forward = np.array([math.cos(heading), math.sin(heading)])
    for sign in [1, -1]:
        line = start + sign * np.arange(resolution / 2, reach, resolution / 2)[:, None] * forward
        free = line[costmap.free(line)]
        if len(free):
            candidates.append(free[0])
    component = None
    if goal is not None and costmap.free(goal)[0]:
        # Strict diagonal moves have the same connectivity as four-connected cells.
        components, _ = label(costmap.costs < 253)
        x, y = costmap.cells(goal)[0]
        component = components[y, x]
    options = []
    for target in candidates:
        delta = target - start
        length = np.linalg.norm(delta)
        bearing = math.atan2(delta[1], delta[0])
        x, y = costmap.cells(target)[0]
        disconnected = component is not None and components[y, x] != component
        for sign in [1, -1]:
            turn = math.remainder(bearing - heading + (math.pi if sign < 0 else 0), math.tau)
            options.append((length + radius * abs(turn), disconnected, turn, sign * length, target))
    for _, _, turn, travel, target in sorted(options, key=lambda v: v[:2]):
        # Crossing unknown in the final map must never be treated as escaping inflation.
        line = np.linspace(start, target, math.ceil(abs(travel) / (resolution / 2)) + 1)
        if any(center_cost(costmap, point) == 255 for point in line):
            continue
        if safe_motion(grids_and_poses, outline, turn, travel):
            return turn, travel, target
    return None


class RecoveryAction:
    """Own one Nav2 behavior until its terminal result, including late acceptance."""
    def __init__(self, client, request):
        self.sent = client.send_goal_async(request)
        self.handle = None
        self.result = None
        self.canceled = False

    def cancel(self):
        if self.canceled:
            return
        self.canceled = True
        def cancel_accepted(future):
            handle = future.result()
            if handle and handle.accepted:
                handle.cancel_goal_async()
        self.sent.add_done_callback(cancel_accepted)

    def status(self):
        if not self.sent.done():
            return None
        if self.result is None:
            self.handle = self.sent.result()
            if self.handle is None or not self.handle.accepted:
                return 6
            self.result = self.handle.get_result_async()
        return self.result.result().status if self.result.done() else None
