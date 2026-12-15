"""Bounded map-frame costmap evidence for Edge reservation priority exchanges."""

import base64
import math

import numpy as np

from .geometry import OccupancyGrid


_RADIUS_M = 1.4
_MAX_HALF = 192  # At most 385² cells, under 50 kB after base64 encoding.
_MAX_AGE_NS = 1_500_000_000


def _fresh(stamp_ns, now_ns):
    return (type(stamp_ns) is int and type(now_ns) is int
            and stamp_ns > 0 and 0 <= now_ns - stamp_ns <= _MAX_AGE_NS)


def _half(resolution):
    if type(resolution) not in (int, float) or not _RADIUS_M / _MAX_HALF <= resolution <= .2:
        raise ValueError('Invalid or unsupported costmap resolution')
    return math.ceil(_RADIUS_M / resolution)


def _planar(values):
    return len(values) == 3 and all(type(v) in (float, int) and math.isfinite(v) for v in values)


def _origin(info):
    p, q = info.origin.position, info.origin.orientation
    if (not _planar([p.x, p.y, p.z]) or not _planar([q.x, q.y, q.z]) or not math.isfinite(q.w)
            or abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or abs(math.hypot(q.z, q.w) - 1.) > 1e-5):
        raise ValueError('Expected a planar costmap origin')
    return [p.x, p.y, math.atan2(2 * q.z * q.w, q.w**2 - q.z**2)]


def encode_clearance(message, pose, now_ns):
    """Crop a ROS OccupancyGrid around the robot, padding off-map cells as unknown."""
    try:
        stamp = message.header.stamp
        if (message.header.frame_id != 'map' or type(stamp.sec) is not int or type(stamp.nanosec) is not int
                or not 0 <= stamp.nanosec < 1_000_000_000):
            return None
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if not _fresh(stamp_ns, now_ns) or not _planar(pose):
            return None
        info = message.info
        w, h, resolution = info.width, info.height, info.resolution
        half = _half(resolution)
        if (type(w) is not int or type(h) is not int or min(w, h) <= 0 or len(message.data) != w*h):
            return None
        cells = np.asarray(message.data)
        if cells.ndim != 1 or cells.dtype.kind not in 'iu' or cells.min() < -1 or cells.max() > 100:
            return None
        x, y, yaw = _origin(info)
        grid = OccupancyGrid(cells.reshape(h, w), resolution, (x, y, yaw), blocked_at=100)
        col, row = map(math.floor, grid.grid_points([pose[:2]])[0])
        if not (0 <= col < w and 0 <= row < h):
            return None
        side = 2 * half + 1
        left, bottom = col - half, row - half
        c0, r0 = max(0, left), max(0, bottom)
        c1, r1 = min(w, left + side), min(h, bottom + side)
        crop = np.full((side, side), -1, dtype=np.int8)
        crop[r0-bottom:r1-bottom, c0-left:c1-left] = grid.data[r0:r1, c0:c1]
        c, s = math.cos(yaw), math.sin(yaw)
        origin = [x + resolution * (c*left - s*bottom), y + resolution * (s*left + c*bottom), yaw]
        # Nav2 99 is the inflation band. The full padded footprint is checked
        # on Edge, so only unknown and lethal cells need separate bit planes.
        packed = np.packbits([crop == -1, crop == 100]).tobytes()
        return {'frame_id': 'map', 'stamp_ns': stamp_ns, 'origin': origin, 'side': side,
                'resolution': resolution, 'cells': base64.b64encode(packed).decode('ascii')}
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None


def decode_clearance(packet, pose, now_ns):
    """Reject missing, stale or geometrically inconsistent evidence without granting a swap."""
    try:
        if (not isinstance(packet, dict) or packet['frame_id'] != 'map'
                or not _fresh(packet['stamp_ns'], now_ns) or not _planar(pose)):
            return None
        half = _half(packet['resolution'])
        side, origin, encoded = packet['side'], packet['origin'], packet['cells']
        if (type(side) is not int or side != 2 * half + 1 or not isinstance(origin, list)
                or not _planar(origin) or abs(origin[2]) > math.pi):
            return None
        count = side * side
        size = (2 * count + 7) // 8
        if not isinstance(encoded, str) or len(encoded) != 4 * ((size + 2) // 3):
            return None
        packed = base64.b64decode(encoded, validate=True)
        if len(packed) != size:
            return None
        bits = np.unpackbits(np.frombuffer(packed, dtype=np.uint8))
        unknown, lethal = bits[:count], bits[count:2*count]
        if bits[2*count:].any() or (unknown & lethal).any():
            return None
        cells = (100 * lethal.astype(np.int8) - unknown.astype(np.int8)).reshape(side, side)
        grid = OccupancyGrid(cells, packet['resolution'], origin, blocked_at=100)
        center = grid.grid_points([pose[:2]])[0]
        if not np.all((half - 1e-7 <= center) & (center <= half + 1. + 1e-7)):
            return None
        return grid
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
