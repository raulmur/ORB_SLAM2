"""Render a short stereo sequence of a textured room in the KITTI folder layout (for a check without any data)."""
import os

import numpy as np

WIDTH, HEIGHT, FOCAL, BASELINE, RATE = 640, 400, 400.0, 0.12, 20.0
HALF_ROOM = np.array([4.0, 2.0, 5.0])
SETTINGS = """%YAML:1.0
Camera.fx: {f}
Camera.fy: {f}
Camera.cx: {cx}
Camera.cy: {cy}
Camera.k1: 0.0
Camera.k2: 0.0
Camera.p1: 0.0
Camera.p2: 0.0
Camera.width: {w}
Camera.height: {h}
Camera.fps: {rate}
Camera.bf: {bf}
Camera.RGB: 1
ThDepth: 40
ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
"""


def texture(random, size=1024):
    """Blocks of several sizes: many corners at every scale."""
    image = np.zeros((size, size))
    for block in (8, 16, 32, 64):
        image += np.kron(random.rand(size // block, size // block), np.ones((block, block)))
    return 255.0 * (image - image.min()) / (image.max() - image.min())


def pose(time):
    """Camera to world: a slow curve with a changing heading."""
    yaw, pitch = 0.35 * np.sin(0.6 * time), 0.08 * np.sin(0.9 * time)
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    rotation = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]).dot(np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]]))
    return rotation, np.array([1.2 * np.sin(0.5 * time), 0.3 * np.sin(0.8 * time), -2.5 + 0.35 * time])


def render(rotation, centre, rays, textures):
    """Look up the texture where each ray leaves the room."""
    directions = rays.dot(rotation.T)
    with np.errstate(divide="ignore"):
        distances = np.where(directions > 0, HALF_ROOM - centre, -HALF_ROOM - centre) / directions
    distances = np.where(directions == 0, np.inf, distances)
    axis = distances.argmin(1)
    index = np.arange(len(rays))
    points = centre + distances[index, axis][:, None] * directions
    wall = 2 * axis + (directions[index, axis] > 0)
    u = np.choose(axis, [points[:, 1], points[:, 0], points[:, 0]])
    v = np.choose(axis, [points[:, 2], points[:, 2], points[:, 1]])
    a, b = (u + 5.0) * 100.0, (v + 5.0) * 100.0
    i, j = a.astype(int), b.astype(int)
    fa, fb = a - i, b - j
    value = ((1 - fa) * (1 - fb) * textures[wall, i, j] + fa * (1 - fb) * textures[wall, i + 1, j]
             + (1 - fa) * fb * textures[wall, i, j + 1] + fa * fb * textures[wall, i + 1, j + 1])
    return value.reshape(HEIGHT, WIDTH).astype(np.uint8)


def write(folder, frames=160):
    """Write images (PGM data, OpenCV looks at the content), times.txt and settings.yaml; return the true centres."""
    textures = np.stack([texture(np.random.RandomState(k)) for k in range(6)])
    cx, cy = WIDTH / 2.0, HEIGHT / 2.0
    x, y = np.meshgrid(np.arange(WIDTH), np.arange(HEIGHT))
    rays = np.stack([(x.ravel() - cx) / FOCAL, (y.ravel() - cy) / FOCAL, np.ones(WIDTH * HEIGHT)], 1)
    for name in ("image_0", "image_1"):
        os.makedirs(os.path.join(folder, name))
    centres = []
    for k in range(frames):
        rotation, centre = pose(k / RATE)
        centres.append(centre)
        for name, offset in (("image_0", 0.0), ("image_1", BASELINE)):
            image = render(rotation, centre + rotation[:, 0] * offset, rays, textures)
            with open(os.path.join(folder, name, "{:06d}.png".format(k)), "wb") as out:
                out.write("P5 {} {} 255\n".format(WIDTH, HEIGHT).encode() + image.tobytes())
    with open(os.path.join(folder, "times.txt"), "w") as out:
        out.writelines("{:.6f}\n".format(k / RATE) for k in range(frames))
    with open(os.path.join(folder, "settings.yaml"), "w") as out:
        out.write(SETTINGS.format(f=FOCAL, cx=cx, cy=cy, w=WIDTH, h=HEIGHT, rate=RATE, bf=FOCAL * BASELINE))
    return np.array(centres)
