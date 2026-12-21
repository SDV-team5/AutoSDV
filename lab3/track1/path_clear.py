"""Additional Stage 3 stop hold using returns before clustering and map subtraction."""
import math

import numpy as np

CLOUD = '/sensing/lidar/concatenated/pointcloud'
CLEAR_SECONDS = 1.5
MAX_GAP = .30
# Car C rear axle to nose and half body width plus the planner's lateral margin.
FRONT = .362
HALF_WIDTH = .333 / 2 + .30


def corridor(msg, reach):
    """Return blocked, clear, or unknown for one forward-facing Robin-W scan."""
    if msg.header.frame_id != 'base_link' or msg.width * msg.height < 100:
        return 'unknown'
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if not all(k in offsets and 0 <= offsets[k] <= msg.point_step-4 for k in 'xyz'):
        return 'unknown'
    if msg.row_step < msg.width*msg.point_step or len(msg.data) != msg.row_step*msg.height:
        return 'unknown'
    x, y, z = (np.ndarray((msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
                          buffer=msg.data, offset=offsets[k], strides=(msg.row_step, msg.point_step))
               for k in 'xyz')
    # Use the body of a standing obstacle, above ground returns. Do not wait for
    # a centroid, a labeled pedestrian, or a track ID to survive occlusion.
    valid = np.isfinite(x) & (x > .25) & (x < 60.) & (z > .08) & (z < 1.6)
    if np.count_nonzero(valid & (x <= reach) & (abs(y) <= HALF_WIDTH)) >= 3:
        return 'blocked'
    # Empty/partial scans are not evidence of free space. Require returns
    # beyond the stop region across the full width at its far edge.
    far = valid & (x > reach) & (abs(y) < x*(HALF_WIDTH/reach))
    bins = np.histogram(y[far]/x[far], bins=5, range=(-HALF_WIDTH/reach, HALF_WIDTH/reach))[0]
    return 'clear' if bins.min() >= 4 else 'unknown'


class StopHold:
    def __init__(self, margin):
        self.reach = FRONT + margin + .18
        self.last = self.since = None
        self.state = 'unknown'
        self.held = False
        self.pending = False
        self.restart = None
        self.last_tick = None

    def observe(self, stamp, state):
        if not math.isfinite(stamp) or (self.last is not None and stamp <= self.last):
            self.since = None
            self.state = 'unknown'
            self.pending = True
            return
        if state != 'clear' or (self.last is not None and stamp-self.last > MAX_GAP):
            self.pending = True
        if self.last is None or stamp-self.last > MAX_GAP or state != 'clear':
            self.since = None
        if state == 'clear' and self.since is None:
            self.since = stamp
        self.last, self.state = stamp, state

    def hold(self, now, in_zone, speed):
        # A clear callback can follow a blocked one before the next control tick.
        pending, self.pending = self.pending, False
        if not in_zone and not self.held:
            return False
        if self.last is None or not -.05 <= now-self.last <= MAX_GAP:
            self.since = None
            self.held = True
        elif pending or self.state != 'clear':
            self.held = True
        elif self.held and abs(speed) >= .03:
            self.since = None
        elif (self.held and self.since is not None
              and self.last-self.since >= CLEAR_SECONDS):
            self.held = False
        return self.held

    def limit(self, now, in_zone, speed, requested, smooth_restart):
        """Apply holds immediately. Only ramp an increase after a confirmed clearance."""
        dt = 0. if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        if self.hold(now, in_zone, speed):
            self.restart = 0. if smooth_restart else None
            return 0.
        if self.restart is None:
            return requested
        # Wait for motion before increasing the cap. The native planner may
        # still be holding its own stop after the raw scan has cleared.
        if abs(speed) < .03 or self.restart == 0. or not 0. < dt <= .25:
            self.restart = min(.26, requested)
        else:
            self.restart = min(requested, self.restart + .06*dt)
        result = self.restart
        if result >= requested > .26:
            self.restart = None
        return result


def subscribe(node, margin):
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2

    guard = StopHold(margin)

    def receive(msg):
        stamp = msg.header.stamp
        guard.observe(stamp.sec + stamp.nanosec*1e-9, corridor(msg, guard.reach))

    node.create_subscription(PointCloud2, CLOUD, receive,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    return guard
