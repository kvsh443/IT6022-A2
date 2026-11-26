import math
import os
import xml.etree.ElementTree as ET

import numpy as np


def parse_pose(element):
    v = [float(t) for t in (element.findtext('pose') or '0 0 0 0 0 0').split()]
    return (v[0], v[1], v[2], v[5])


def compose(a, b):
    c, s = math.cos(a[3]), math.sin(a[3])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], a[3] + b[3])


def resolve(uri):
    if not uri.startswith('model://'):
        return None
    name = uri[len('model://'):]
    for root in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':'):
        path = os.path.join(root, name, 'model.sdf')
        if root and os.path.exists(path):
            return ET.parse(path).getroot().find('model')
    return None


class Collector:

    def __init__(self, z):
        self.z = z
        self.segments = []
        self.circles = []
        self.skipped = 0

    def scope(self, element, base):
        for child in element:
            if child.tag == 'model':
                self.model(child, compose(base, parse_pose(child)))
            elif child.tag == 'include':
                model = resolve(child.findtext('uri') or '')
                if model is None:
                    self.skipped += 1
                    continue
                pose = parse_pose(child) if child.find('pose') is not None else parse_pose(model)
                self.model(model, compose(base, pose))

    def model(self, model, base):
        self.scope(model, base)
        for link in model.findall('link'):
            frame = compose(base, parse_pose(link))
            for col in link.findall('collision'):
                self.shape(col.find('geometry'), compose(frame, parse_pose(col)))

    def shape(self, geo, pose):
        if geo is None:
            return
        x, y, pz, yaw = pose
        if geo.find('box/size') is not None:
            sx, sy, sz = (float(v) for v in geo.findtext('box/size').split())
            if pz - sz / 2 <= self.z <= pz + sz / 2:
                c, s = math.cos(yaw), math.sin(yaw)
                pts = [(x + c * dx - s * dy, y + s * dx + c * dy)
                       for dx, dy in ((sx / 2, sy / 2), (-sx / 2, sy / 2),
                                      (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]
                self.segments += [pts[i] + pts[(i + 1) % 4] for i in range(4)]
        elif geo.find('cylinder') is not None:
            sz = float(geo.findtext('cylinder/length'))
            if pz - sz / 2 <= self.z <= pz + sz / 2:
                self.circles.append((x, y, float(geo.findtext('cylinder/radius'))))
        elif geo.find('mesh') is not None:
            self.skipped += 1


def load_obstacles(sdf_path, z):
    collector = Collector(z)
    world = ET.parse(sdf_path).getroot().find('world')
    collector.scope(world, (0.0, 0.0, 0.0, 0.0))
    return (np.array(collector.segments, dtype=float).reshape(-1, 4),
            np.array(collector.circles, dtype=float).reshape(-1, 3), collector.skipped)


def expected_ranges(segments, circles, ox, oy, angles):
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    best = np.full(len(angles), np.inf)
    if len(segments):
        p = segments[:, :2]
        e = segments[:, 2:] - p
        w = p - np.array([ox, oy])
        denom = d[:, :1] * e[:, 1] - d[:, 1:] * e[:, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]) / denom
            u = (w[:, 0] * d[:, 1:] - w[:, 1] * d[:, :1]) / denom
        hit = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        best = np.minimum(best, np.where(hit, t, np.inf).min(axis=1))
    if len(circles):
        f = np.array([ox, oy]) - circles[:, :2]
        b = d @ f.T
        c = np.sum(f * f, axis=1) - circles[:, 2] ** 2
        disc = b * b - c
        with np.errstate(invalid='ignore'):
            t = -b - np.sqrt(disc)
        hit = (disc >= 0) & (t > 0)
        best = np.minimum(best, np.where(hit, t, np.inf).min(axis=1))
    return best
