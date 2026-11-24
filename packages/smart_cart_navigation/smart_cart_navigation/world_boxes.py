"""Shelf boxes of the Gazebo world, for the UWB simulator (NLOS) and the
test scripts (clearance)."""

import math
import xml.etree.ElementTree as ET


def load_boxes(world_sdf):
    """Obstacle boxes (cx, cy, sx, sy, yaw) a cart could hit, from a world SDF."""
    boxes = []
    for m in ET.parse(world_sdf).getroot().iter('model'):
        size = m.find('.//collision//box/size')
        pose = (m.findtext('pose') or '0 0 0 0 0 0').split()
        if size is None or m.get('name') == 'ground_plane':
            continue
        sx, sy, sz = map(float, size.text.split())
        x, y, z, yaw = float(pose[0]), float(pose[1]), float(pose[2]), float(pose[5])
        if z - sz / 2 < 0.5 and sz > 0.05:      # reaches down to cart height
            boxes.append((x, y, sx, sy, yaw))
    return boxes


def segment_hits_box(p, q, box):
    """Check whether the segment p -> q (world x, y) passes through the box."""
    bx, by, sx, sy, yaw = box
    c, s = math.cos(-yaw), math.sin(-yaw)

    def local(pt):
        dx, dy = pt[0] - bx, pt[1] - by
        return c * dx - s * dy, s * dx + c * dy

    (x0, y0), (x1, y1) = local(p), local(q)
    t_lo, t_hi = 0.0, 1.0
    for a0, a1, half in ((x0, x1, sx / 2), (y0, y1, sy / 2)):
        d = a1 - a0
        if abs(d) < 1e-12:
            if abs(a0) > half:
                return False
            continue
        ta, tb = (-half - a0) / d, (half - a0) / d
        if ta > tb:
            ta, tb = tb, ta
        t_lo, t_hi = max(t_lo, ta), min(t_hi, tb)
        if t_lo > t_hi:
            return False
    return True
