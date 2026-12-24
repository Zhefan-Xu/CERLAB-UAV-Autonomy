"""Footprints of the boxes in a Gazebo world and contact checks for the drone's outline."""
import math
import xml.etree.ElementTree as ElementTree

import numpy as np

# Bounding rectangle of CERLAB_quadcopter.stl at the scale of quadcopter.urdf (1.5), body frame, metres.
BODY = np.array([[0.269, 0.242], [-0.240, 0.242], [-0.240, -0.247], [0.269, -0.247]])


def transform(element):
    """2D homogeneous transform of an SDF <pose>."""
    pose = element.find("pose") if element is not None else None
    values = [float(v) for v in pose.text.split()] if pose is not None else [0.0] * 6
    c, s = math.cos(values[5]), math.sin(values[5])
    return np.array([[c, -s, values[0]], [s, c, values[1]], [0, 0, 1]])


def load_boxes(path):
    """Corner points (4x2) of every wall and box collision higher than 0.1 m."""
    world = ElementTree.parse(path).getroot().find("world")
    state = world.find("state")
    placed = {} if state is None else {m.get("name"): transform(m) for m in state.findall("model")}
    boxes = []
    for model in world.findall("model"):
        base = placed.get(model.get("name"), transform(model))
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                size = collision.find("geometry/box/size")
                if size is None:
                    continue
                sx, sy, sz = (float(v) for v in size.text.split())
                if sz < 0.1:
                    continue
                local = np.array([[sx, sy], [-sx, sy], [-sx, -sy], [sx, -sy]]) / 2
                full = base @ transform(link) @ transform(collision)
                boxes.append(local @ full[:2, :2].T + full[:2, 2])
    return boxes


def separation(first, second):
    """Largest gap over the separating axes of two rectangles; negative when they overlap."""
    gap = -math.inf
    for shape in (first, second):
        for i in range(2):
            axis = shape[i + 1] - shape[i]
            axis = axis / np.linalg.norm(axis)
            a, b = first @ axis, second @ axis
            gap = max(gap, a.min() - b.max(), b.min() - a.max())
    return gap


def clearance(track, boxes):
    """Smallest gap between the drone's outline and the boxes along a track of (x, y, yaw)."""
    best = math.inf
    centres = np.array([b.mean(0) for b in boxes])
    radii = np.array([np.linalg.norm(b - b.mean(0), axis=1).max() for b in boxes])
    for x, y, yaw in track:
        c, s = math.cos(yaw), math.sin(yaw)
        outline = BODY @ np.array([[c, s], [-s, c]]) + [x, y]
        near = np.where(np.hypot(*(centres - [x, y]).T) - radii < 0.4 + min(best, 2.0))[0]
        for i in near:
            best = min(best, separation(outline, boxes[i]))
    return best
