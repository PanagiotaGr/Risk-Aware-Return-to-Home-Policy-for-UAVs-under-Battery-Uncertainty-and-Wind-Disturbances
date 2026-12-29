"""Generate the meshes and textures of the photoreal-style valley world.

Everything is procedural and seeded, so no downloaded assets or licences are
involved and the (large) output is never committed. Gazebo axes: x east, y north.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

VERSION = "4"
HALF_WIDTH = 60.0  # detailed corridor: |x| <= 60 m
SOUTH, NORTH = -40.0, 460.0
FAR = 900.0
CENTRE_Y = 210.0
TREE_HEIGHTS = [11.0, 13.0, 9.0, 14.5, 12.0, 16.0]
SITES = [(0.0, 0.0), (35.0, 230.0)]  # home, alternate landing site
HOUSES = [
    (-27.0, 14.0, 0.25, "barn"),
    (-33.0, 48.0, 1.4, "house"),
    (30.0, 92.0, -0.3, "house"),
    (44.0, 118.0, 0.9, "barn"),
    (-36.0, 176.0, 0.1, "house"),
    (-31.0, 300.0, 1.2, "house"),
    (33.0, 352.0, 0.4, "barn"),
    (-40.0, 410.0, -0.5, "house"),
]
rng = np.random.default_rng(20)
LATTICE = rng.random((256, 256)).astype(np.float32)


# --- noise and landscape functions ------------------------------------------
def noise(x, y, scale, offset=0):
    """Smooth value noise in [0, 1] with features of about ``scale`` metres."""
    u = np.asarray(x, np.float32) / scale + 37.7 * offset + 1000
    v = np.asarray(y, np.float32) / scale + 11.3 * offset + 1000
    i, j = np.floor(u).astype(np.int32), np.floor(v).astype(np.int32)
    fu, fv = u - i, v - j
    fu, fv = fu * fu * (3 - 2 * fu), fv * fv * (3 - 2 * fv)
    a, b = LATTICE[i & 255, j & 255], LATTICE[(i + 1) & 255, j & 255]
    c, d = LATTICE[i & 255, (j + 1) & 255], LATTICE[(i + 1) & 255, (j + 1) & 255]
    return (a * (1 - fu) + b * fu) * (1 - fv) + (c * (1 - fu) + d * fu) * fv


def fractal(x, y, scale, octaves=4, offset=0):
    total, weight = 0.0, 0.0
    for k in range(octaves):
        total = total + noise(x, y, scale / 2**k, offset + k) / 2**k
        weight += 1 / 2**k
    return total / weight


def smooth(value, low, high):
    t = np.clip((value - low) / (high - low), 0, 1)
    return t * t * (3 - 2 * t)


def road_x(y):
    """Centre of the gravel road."""
    return -9.0 + 5.0 * np.sin(y / 55.0) + 2.0 * np.sin(y / 21.0)


def height(x, y):
    x, y = np.asarray(x, float), np.asarray(y, float)
    outside = np.hypot(np.maximum(np.abs(x) - 70, 0), np.maximum(np.abs(y - CENTRE_Y) - 330, 0))
    hills = 150 * smooth(outside, 0, 620) * (0.25 + 0.95 * fractal(x, y, 420, 5, 9))
    rolling = 5.0 * (fractal(x, y, 110, 3, 3) - 0.5)
    result = rolling + hills
    road = smooth(np.abs(x - road_x(y)), 2.5, 8)
    result = result - 0.12 * (1 - road)
    for sx, sy in SITES:
        result = result * smooth(np.hypot(x - sx, y - sy), 7, 26)
    for hx, hy, _, _ in HOUSES:
        blend = smooth(np.hypot(x - hx, y - hy), 9, 20)
        result = result * blend + base_height(hx, hy) * (1 - blend)
    return result


def base_height(x, y):
    return 5.0 * float(fractal(np.array([x]), np.array([y]), 110, 3, 3)[0] - 0.5)


def ground_colour(x, y, metres_per_pixel):
    """Return an RGB float image of the ground at world coordinates."""
    dry = fractal(x, y, 60, 4, 21)
    patch = fractal(x, y, 9, 4, 31)
    lush = np.array([0.215, 0.30, 0.10], np.float32)
    straw = np.array([0.46, 0.42, 0.21], np.float32)
    olive = np.array([0.30, 0.335, 0.135], np.float32)
    soil = np.array([0.37, 0.29, 0.20], np.float32)

    def mix(a, b, t):
        return a * (1 - t[..., None]) + b * t[..., None]

    colour = mix(np.broadcast_to(lush, (*x.shape, 3)), olive, smooth(patch, 0.35, 0.65))
    colour = mix(colour, straw, 0.75 * smooth(dry, 0.48, 0.68))
    colour = mix(colour, soil, 0.7 * smooth(fractal(x, y, 14, 4, 41), 0.64, 0.74))

    # Cultivated parcels in the wider valley, with plough lines.
    parcel = np.floor((x + 0.25 * y) / 95).astype(int) * 7 + np.floor((y - 0.2 * x) / 130).astype(int)
    farmed = smooth(np.abs(x), 62, 74) * (1 - smooth(np.abs(x), 210, 300))
    tone = LATTICE[parcel & 255, 5]
    crop = np.where(tone[..., None] < 0.4, straw * 1.08, np.where(tone[..., None] < 0.7, lush * 0.95, soil))
    crop = crop * (1 + 0.06 * np.sin((x + 0.25 * y) * 2 * math.pi / 3.2))[..., None]
    colour = mix(colour, crop.astype(np.float32), 0.85 * farmed)

    # Forest floor and rock on the hills.
    away = np.hypot(np.maximum(np.abs(x) - 70, 0), np.maximum(np.abs(y - CENTRE_Y) - 330, 0))
    forest = smooth(away, 150, 300)
    colour = mix(colour, np.array([0.15, 0.20, 0.085], np.float32), 0.85 * forest)
    colour = mix(colour, np.array([0.45, 0.43, 0.39], np.float32),
                 forest * smooth(fractal(x, y, 90, 5, 51), 0.60, 0.70))

    # Gravel road with two wheel tracks and a grassy middle.
    offset = np.abs(x - road_x(y)) + 0.5 * (patch - 0.5)
    gravel = np.array([0.52, 0.47, 0.39], np.float32)
    colour = mix(colour, gravel * 0.94, 1 - smooth(offset, 1.9, 2.7))
    colour = mix(colour, gravel * 1.12, np.exp(-(((offset - 0.95) / 0.38) ** 2)))
    colour = mix(colour, olive * 1.05, 0.55 * np.exp(-((offset / 0.35) ** 2)) * smooth(patch, 0.4, 0.6))

    if metres_per_pixel < 0.1:
        # Grass texture: fine clumps, blades and small stones.
        clump = noise(x, y, 0.55, 61) - 0.5
        fine = noise(x, y, 0.14, 62) - 0.5
        blade = noise(x * 2.4, y * 0.8, 0.09, 63) - 0.5
        grass = smooth(offset, 1.7, 2.8)
        shade = 1 + (0.42 * clump + 0.45 * fine + 0.45 * blade) * (0.35 + 0.65 * grass)
        colour = colour * shade[..., None]
        flower = (noise(x, y, 0.16, 71) > 0.965) & (dry < 0.5) & (offset > 4)
        colour = np.where(flower[..., None], np.array([0.82, 0.80, 0.55], np.float32), colour)
    else:
        colour = colour * (0.9 + 0.2 * noise(x, y, 3.0, 64))[..., None]

    # Aerial perspective: distant hills fade towards the haze at the horizon.
    haze = 0.62 * smooth(away, 120, 850)
    return np.clip(mix(colour, np.array([0.60, 0.70, 0.79], np.float32), haze), 0, 1)


# --- mesh helpers -----------------------------------------------------------
class Mesh:
    """Triangle soup with UVs and per-vertex normals, written as OBJ."""

    def __init__(self):
        self.parts = []

    def add(self, vertices, uvs, normals=None):
        """Add an (n, 3, 3) array of triangles."""
        vertices = np.asarray(vertices, float).reshape(-1, 3, 3)
        uvs = np.asarray(uvs, float).reshape(-1, 3, 2)
        if normals is None:
            flat = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
            flat /= np.linalg.norm(flat, axis=1, keepdims=True) + 1e-12
            normals = np.repeat(flat[:, None], 3, axis=1)
        self.parts.append((vertices, uvs, np.asarray(normals, float).reshape(-1, 3, 3)))
        return self

    def quad(self, a, b, c, d, uv=((0, 0), (1, 0), (1, 1), (0, 1))):
        return self.add([[a, b, c], [a, c, d]], [[uv[0], uv[1], uv[2]], [uv[0], uv[2], uv[3]]])

    def write(self, path):
        v, t, n = (np.concatenate([p[k] for p in self.parts]) for k in range(3))
        v, t, n = v.reshape(-1, 3), t.reshape(-1, 2), n.reshape(-1, 3)
        with open(path, "w") as out:
            np.savetxt(out, v, "v %.3f %.3f %.3f")
            np.savetxt(out, t, "vt %.4f %.4f")
            np.savetxt(out, n, "vn %.3f %.3f %.3f")
            index = np.arange(1, len(v) + 1).reshape(-1, 3)
            np.savetxt(out, np.repeat(index, 3, axis=1), "f %d/%d/%d %d/%d/%d %d/%d/%d")


def grid_mesh(xs, ys, uv_box, skip=None):
    """Terrain patch with smooth normals. ``uv_box`` is (x0, x1, y0, y1) of the texture."""
    gx, gy = np.meshgrid(xs, ys)
    points = np.stack([gx, gy, height(gx, gy)], -1)
    e = 0.5
    normal = np.stack([
        height(gx - e, gy) - height(gx + e, gy), height(gx, gy - e) - height(gx, gy + e),
        np.full(gx.shape, 2 * e)], -1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    x0, x1, y0, y1 = uv_box
    uv = np.stack([(gx - x0) / (x1 - x0), (gy - y0) / (y1 - y0)], -1)

    def triangles(a):
        p, q, r, s = a[:-1, :-1], a[:-1, 1:], a[1:, 1:], a[1:, :-1]
        return np.stack([np.stack([p, q, r], 2), np.stack([p, r, s], 2)], 2).reshape(-1, 3, a.shape[-1])

    v, t, n = triangles(points), triangles(uv), triangles(normal)
    if skip is not None:
        keep = ~skip(v[..., 0].mean(1), v[..., 1].mean(1))
        v, t, n = v[keep], t[keep], n[keep]
    return Mesh().add(v, t, n)


def save(image, path, quality=92):
    Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).save(path, quality=quality)


def paint(x0, x1, y0, y1, size):
    """Paint a top-down texture; image row 0 is north."""
    px = (np.arange(size) + 0.5) / size
    x, y = np.meshgrid(x0 + px * (x1 - x0), y1 - px * (y1 - y0))
    return ground_colour(x.astype(np.float32), y.astype(np.float32), (x1 - x0) / size)


# --- vegetation -------------------------------------------------------------
def tube(mesh, start, end, r0, r1, uv, sides=7):
    start, end = np.asarray(start, float), np.asarray(end, float)
    axis = (end - start) / (np.linalg.norm(end - start) + 1e-9)
    side = np.cross(axis, [0.31, 0.95, 0.1])
    side /= np.linalg.norm(side)
    other = np.cross(axis, side)
    ring = np.arange(sides + 1) * 2 * np.pi / sides
    spoke = np.cos(ring)[:, None] * side + np.sin(ring)[:, None] * other
    a, b = start + r0 * spoke, end + r1 * spoke
    for k in range(sides):
        mesh.add([[a[k], a[k + 1], b[k + 1]], [a[k], b[k + 1], b[k]]], np.tile(uv, (6, 1)),
                 [[spoke[k], spoke[k + 1], spoke[k + 1]], [spoke[k], spoke[k + 1], spoke[k]]])


def leaf_uv(random, count, row):
    """Pick a random cell in one row of the 16 x 4 foliage palette."""
    u = (random.integers(0, 16, count) + 0.5) / 16
    return np.repeat(np.stack([u, np.full(count, (row + 0.5) / 4)], -1)[:, None], 3, axis=1)


def broadleaf(seed, tall):
    random = np.random.default_rng(seed)
    mesh = Mesh()
    bark = [0.53, 0.875]
    fork = np.array([random.normal(0, 0.15), random.normal(0, 0.15), 0.32 * tall])
    tube(mesh, (0, 0, -0.5), fork, 0.030 * tall, 0.022 * tall, bark, 9)
    blobs = []
    for k in range(9):
        angle = k * 2.4 + random.normal(0, 0.3)
        reach = tall * random.uniform(0.12, 0.27)
        tip = fork + [reach * math.cos(angle), reach * math.sin(angle), tall * random.uniform(0.12, 0.5)]
        tube(mesh, fork, tip, 0.012 * tall, 0.004 * tall, bark, 5)
        blobs.append((tip, tall * random.uniform(0.12, 0.19)))
    blobs.append((fork + [0, 0, 0.45 * tall], 0.17 * tall))
    crown = np.mean([b[0] for b in blobs], axis=0)
    for centre, radius in blobs:
        count = 620
        direction = random.normal(size=(count, 3))
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        point = centre + direction * radius * random.uniform(0.62, 1.05, (count, 1)) * [1, 1, 0.8]
        size = 0.021 * tall * random.uniform(0.7, 1.4, (count, 1, 1))
        triangle = point[:, None] + size * random.normal(size=(count, 3, 3))
        # Normals follow the crown, which shades the foliage as a soft volume.
        outward = point - crown + [0, 0, 0.12 * tall]
        outward /= np.linalg.norm(outward, axis=1, keepdims=True)
        mesh.add(triangle, leaf_uv(random, count, 0 if seed % 2 else 1), np.repeat(outward[:, None], 3, 1))
    return mesh


def conifer(seed, tall):
    random = np.random.default_rng(seed)
    mesh = Mesh()
    tube(mesh, (0, 0, -0.5), (0, 0, 0.97 * tall), 0.017 * tall, 0.002 * tall, [0.53, 0.875], 7)
    for layer in np.linspace(0.12, 0.98, 30):
        reach = tall * (0.215 * (1 - layer) ** 0.85 + 0.008)
        branches = int(8 + 9 * (1 - layer))
        for angle in np.arange(branches) * 2 * np.pi / branches + random.uniform(0, 6):
            length = reach * random.uniform(0.75, 1.12)
            count = 9
            along = np.linspace(0.12, 1.0, count)
            forward = np.array([math.cos(angle), math.sin(angle), 0])
            side = np.array([-math.sin(angle), math.cos(angle), 0])
            base = np.array([0, 0, layer * tall]) + along[:, None] * length * forward
            base[:, 2] -= 0.42 * length * along**1.4 + random.normal(0, 0.006 * tall, count)
            width = 0.30 * length * (1.15 - along) + 0.012 * tall
            left = base + side * width[:, None] + forward * 0.05 * length
            left[:, 2] -= 0.35 * width
            right = base - side * width[:, None] + forward * 0.05 * length
            right[:, 2] -= 0.35 * width
            tip = base + forward * 0.20 * length
            tip[:, 2] -= 0.04 * length
            back = base - forward * 0.06 * length
            triangle = np.concatenate([np.stack([back, tip, left], 1), np.stack([back, right, tip], 1)])
            outward = np.tile(forward * 0.75 + [0, 0, 0.65], (2 * count, 3, 1))
            mesh.add(triangle, leaf_uv(random, 2 * count, 2), outward)
    return mesh


def far_tree(random, x, y, z, tall, dark):
    """Low-poly crown for hills beyond the corridor."""
    ring = np.arange(7) * 2 * np.pi / 6 + random.uniform(0, 1)
    triangles, normals = [], []
    layers = ((0.12, 0.20, 0.62), (0.40, 0.15, 1.0)) if dark else ((0.12, 0.24, 0.55), (0.5, 0.25, 0.95))
    for low, radius, top in layers:
        r = radius * tall * random.uniform(0.8, 1.2, 7)
        r[6] = r[0]
        edge = np.stack([x + r * np.cos(ring), y + r * np.sin(ring), np.full(7, z + low * tall)], -1)
        apex = np.array([x, y, z + top * tall])
        for k in range(6):
            triangles.append([edge[k], edge[k + 1], apex])
            normals.append([[math.cos(ring[k]), math.sin(ring[k]), 0.6],
                            [math.cos(ring[k + 1]), math.sin(ring[k + 1]), 0.6], [0, 0, 1]])
    return triangles, normals


def foliage_palette(path):
    random = np.random.default_rng(3)
    rows = [(0.26, 0.36, 0.10), (0.35, 0.40, 0.13), (0.12, 0.215, 0.105), (0.31, 0.25, 0.185)]
    image = np.zeros((4, 16, 3))
    for r, base in enumerate(rows):
        shade = random.uniform(0.68, 1.35, (16, 1))
        image[3 - r] = np.array(base) * shade + random.normal(0, 0.012, (16, 3))
    Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).resize((256, 64), 0).save(path)


# --- buildings and props ----------------------------------------------------
def facade(path, kind):
    """Atlas: top half roof, bottom half wall with doors and windows."""
    random = np.random.default_rng(5 if kind == "house" else 6)
    size = 1024
    gy, gx = np.mgrid[0:size, 0:size].astype(np.float32)
    grain = fractal(gx, gy, 90, 5, 81)[..., None]
    if kind == "house":
        wall = np.array([0.80, 0.755, 0.66]) * (0.86 + 0.24 * grain)
        course = (gy // 26).astype(int)
        shift = (gx + 13 * (course % 2)) % 26
        tone = LATTICE[course & 255, ((gx + 13 * (course % 2)) // 26).astype(int) & 255]
        roof = np.array([0.56, 0.28, 0.18]) * (0.72 + 0.5 * tone + 0.0 * shift)[..., None]
        roof *= (0.62 + 0.38 * np.sin(np.pi * shift / 26) ** 0.6)[..., None]
        roof *= (0.7 + 0.3 * (gy % 26) / 26)[..., None]
    else:
        plank = (gx // 32).astype(int)
        wall = np.array([0.43, 0.245, 0.17]) * (0.75 + 0.45 * LATTICE[plank & 255, 9])[..., None]
        wall *= np.where((gx % 32) < 2.5, 0.45, 1.0)[..., None] * (0.82 + 0.35 * grain)
        roof = np.array([0.50, 0.52, 0.53]) * (0.80 + 0.22 * np.sin(gx * 2 * np.pi / 22))[..., None]
        roof *= 0.82 + 0.35 * grain
        rust = smooth(fractal(gx, gy, 160, 5, 91), 0.60, 0.74)[..., None]
        roof = roof * (1 - rust) + np.array([0.42, 0.26, 0.17]) * rust
    image = np.concatenate([roof[: size // 2], wall[size // 2:]])
    picture = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
    draw = ImageDraw.Draw(picture)
    top = size // 2
    if kind == "house":
        draw.rectangle((0, size - 46, size, size), fill=(121, 113, 101))
        for x in (90, 330, 780):
            draw.rectangle((x - 9, top + 131, x + 119, top + 329), fill=(233, 229, 217))
            draw.rectangle((x, top + 140, x + 110, top + 320), fill=(44, 58, 71))
            draw.polygon([(x, top + 140), (x + 70, top + 140), (x, top + 270)], fill=(96, 118, 136))
            draw.line((x + 55, top + 140, x + 55, top + 320), fill=(233, 229, 217), width=7)
            draw.line((x, top + 225, x + 110, top + 225), fill=(233, 229, 217), width=7)
            draw.rectangle((x - 62, top + 134, x - 12, top + 326), fill=(66, 92, 81))
            draw.rectangle((x + 122, top + 134, x + 172, top + 326), fill=(66, 92, 81))
            for y in range(top + 142, top + 322, 12):
                draw.line((x - 58, y, x - 16, y), fill=(50, 73, 64), width=3)
                draw.line((x + 126, y, x + 168, y), fill=(50, 73, 64), width=3)
        draw.rectangle((555, top + 150, 665, size - 40), fill=(92, 60, 40))
        draw.rectangle((570, top + 166, 650, top + 300), fill=(74, 47, 31))
    else:
        draw.rectangle((340, top + 150, 684, size), fill=(82, 45, 32))
        for a, b in (((340, top + 150), (512, size)), ((512, top + 150), (340, size)),
                     ((512, top + 150), (684, size)), ((684, top + 150), (512, size))):
            draw.line((*a, *b), fill=(205, 196, 180), width=10)
        draw.rectangle((340, top + 150, 684, size), outline=(205, 196, 180), width=12)
        draw.line((512, top + 150, 512, size), fill=(205, 196, 180), width=12)
    dirt = random.normal(0, 4, (size, size, 1))
    picture = np.asarray(picture.filter(ImageFilter.GaussianBlur(0.7)), float) + dirt
    Image.fromarray(np.clip(picture, 0, 255).astype(np.uint8)).save(path, quality=93)


def building(kind):
    """Gabled building; the ridge runs along x."""
    length, depth, wall, ridge = (11.0, 7.5, 3.3, 5.7) if kind == "house" else (14.0, 9.0, 4.2, 7.6)
    a, b, over = length / 2, depth / 2, 0.55
    mesh = Mesh()
    full = ((0, 0), (1, 0), (1, 0.5), (0, 0.5))
    plain = ((0.18, 0.02), (0.30, 0.02), (0.30, 0.1), (0.18, 0.1)) if kind == "house" else (
        (0, 0), (0.33, 0), (0.33, 0.5), (0, 0.5))
    mesh.quad((-a, -b, -1), (a, -b, -1), (a, -b, wall), (-a, -b, wall), full)
    mesh.quad((a, b, -1), (-a, b, -1), (-a, b, wall), (a, b, wall), full)
    mesh.quad((a, -b, -1), (a, b, -1), (a, b, wall), (a, -b, wall), plain)
    mesh.quad((-a, b, -1), (-a, -b, -1), (-a, -b, wall), (-a, b, wall), plain)
    gable = [plain[0], plain[1], ((plain[0][0] + plain[1][0]) / 2, plain[2][1])]
    mesh.add([[(a, -b, wall), (a, b, wall), (a, 0, ridge)]], [gable])
    mesh.add([[(-a, b, wall), (-a, -b, wall), (-a, 0, ridge)]], [gable])
    slope = (ridge - wall) / b
    eave = wall - over * slope
    roof = ((0, 0.52), (1, 0.52), (1, 0.98), (0, 0.98))
    for lift in (0.02, 0.17):
        mesh.quad((-a - over, -b - over, eave + lift), (a + over, -b - over, eave + lift),
                  (a + over, 0, ridge + lift), (-a - over, 0, ridge + lift), roof)
        mesh.quad((a + over, b + over, eave + lift), (-a - over, b + over, eave + lift),
                  (-a - over, 0, ridge + lift), (a + over, 0, ridge + lift), roof)
    if kind == "house":
        x, y, s = 2.6, 1.3, 0.38
        corners = [(x - s, y - s), (x + s, y - s), (x + s, y + s), (x - s, y + s)]
        for k in range(4):
            (x0, y0), (x1, y1) = corners[k], corners[(k + 1) % 4]
            mesh.quad((x0, y0, 4), (x1, y1, 4), (x1, y1, 6.7), (x0, y0, 6.7), plain)
        mesh.quad(*[(cx, cy, 6.7) for cx, cy in corners], plain)
    return mesh


def pad_texture(path, letter):
    size = 1024
    gy, gx = np.mgrid[0:size, 0:size].astype(np.float32)
    base = 0.50 + 0.16 * (fractal(gx, gy, 220, 6, 95) - 0.5) + rng.normal(0, 0.018, (size, size))
    image = Image.fromarray((np.repeat(base[..., None], 3, 2) * [255, 250, 241]).clip(0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    for k in (0, size // 2, size - 1):
        draw.line((k, 0, k, size), fill=(88, 86, 82), width=5)
        draw.line((0, k, size, k), fill=(88, 86, 82), width=5)
    colour = (226, 224, 216) if letter == "H" else (222, 170, 58)
    draw.ellipse((110, 110, size - 110, size - 110), outline=colour, width=38)
    font = ImageFont.load_default(size=520)
    draw.text((size / 2, size / 2), letter, font=font, fill=colour, anchor="mm", stroke_width=14, stroke_fill=colour)
    worn = np.asarray(image, float) * (0.86 + 0.2 * fractal(gx, gy, 60, 5, 97))[..., None]
    Image.fromarray(worn.clip(0, 255).astype(np.uint8)).save(path, quality=93)


def sky_dome(folder):
    """Inward-facing dome with a gradient sky, a sun glow and layered clouds."""
    width, rows = 4096, 1024
    azimuth = np.linspace(0, 2 * np.pi, width, endpoint=False, dtype=np.float32)
    elevation = np.linspace(np.pi / 2, -0.12, rows, dtype=np.float32)
    az, el = np.meshgrid(azimuth, elevation)
    up = np.clip(np.sin(el), 0, 1)
    zenith, horizon = np.array([0.20, 0.40, 0.72]), np.array([0.74, 0.82, 0.88])
    colour = zenith + (horizon - zenith) * ((1 - up) ** 3.4)[..., None]
    direction = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)
    sun = np.array([0.50, -0.42, 0.76])
    angle = direction @ (sun / np.linalg.norm(sun))
    colour = colour + np.array([0.30, 0.26, 0.18]) * (np.clip(angle, 0, 1) ** 24)[..., None]
    # Project the clouds on a plane so that they shrink towards the horizon.
    px, py = direction[..., 0] / (up + 0.10), direction[..., 1] / (up + 0.10)
    density = fractal(px * 100, py * 100, 95, 7, 111)
    cover = smooth(density, 0.53, 0.70) * smooth(up, 0.02, 0.20)
    lit = fractal(px * 100 + 5, py * 100 - 4, 95, 7, 111)
    shade = 0.80 + 1.1 * np.clip(density - lit + 0.06, 0, 0.18)
    cloud = np.array([1.0, 0.985, 0.965]) * shade[..., None]
    colour = colour * (1 - 0.92 * cover[..., None]) + cloud * 0.92 * cover[..., None]
    colour[az.shape[0] - 1:] = horizon
    save(colour, folder / "sky.jpg", 93)

    radius = 2600.0
    u = np.linspace(0, 1, 65)
    v = np.linspace(0, 1, 25)
    uu, vv = np.meshgrid(u, v)
    e = np.pi / 2 + (-0.12 - np.pi / 2) * (1 - vv)
    a = uu * 2 * np.pi
    p = radius * np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1)
    t = np.stack([uu, vv], -1)
    mesh = Mesh()
    for i in range(24):
        for j in range(64):
            q = [p[i, j], p[i, j + 1], p[i + 1, j + 1], p[i + 1, j]]
            w = [t[i, j], t[i, j + 1], t[i + 1, j + 1], t[i + 1, j]]
            mesh.add([[q[0], q[2], q[1]], [q[0], q[3], q[2]]], [[w[0], w[2], w[1]], [w[0], w[3], w[2]]])
    mesh.write(folder / "sky.obj")


# --- assembly ---------------------------------------------------------------
def scatter_trees():
    """Place detailed trees beside the flight corridor, clear of every site."""
    random = np.random.default_rng(11)
    placed = []
    attempts = 0
    while len(placed) < 210 and attempts < 60000:
        attempts += 1
        x, y = random.uniform(-HALF_WIDTH, HALF_WIDTH), random.uniform(SOUTH, NORTH)
        if abs(x) < 15 or abs(x - road_x(y)) < 6:
            continue
        if any(math.hypot(x - sx, y - sy) < 20 for sx, sy in SITES):
            continue
        if any(math.hypot(x - hx, y - hy) < 12 for hx, hy, _, _ in HOUSES):
            continue
        # The diversion from the route to the alternate site stays free of trees.
        if 0 < x < 45 and 215 < y < 330 and x > 12 + (330 - y) * -0.1:
            continue
        if random.random() > smooth(float(fractal(np.array([x]), np.array([y]), 45, 3, 77)[0]), 0.38, 0.62):
            continue
        if any(math.hypot(x - tx, y - ty) < 4.2 for tx, ty, *_ in placed):
            continue
        placed.append((x, y, int(random.integers(0, 6)), random.uniform(0.75, 1.2), random.uniform(0, 6.28)))
    return placed


def generate(folder: Path) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    items = []  # name, mesh, texture, pose, options

    tile = 62.5
    for column in range(2):
        for row in range(8):
            x0, y0 = -HALF_WIDTH + 60 * column, SOUTH + tile * row
            name = f"ground_{column}_{row}"
            xs, ys = np.linspace(x0, x0 + 60, 41), np.linspace(y0, y0 + tile, 43)
            grid_mesh(xs, ys, (x0, x0 + 60, y0, y0 + tile)).write(folder / f"{name}.obj")
            save(paint(x0, x0 + 60, y0, y0 + tile, 2048), folder / f"{name}.jpg")
            items.append({"name": name, "mesh": name, "texture": f"{name}.jpg", "roughness": 0.95})

    # The far terrain is cut out under the corridor; edges share the same grid lines.
    xs = np.unique(np.concatenate([np.linspace(-FAR, -60, 90), np.linspace(-60, 60, 41), np.linspace(60, FAR, 90)]))
    ys = np.unique(np.concatenate([np.linspace(CENTRE_Y - FAR, SOUTH, 80), np.linspace(SOUTH, NORTH, 101),
                                   np.linspace(NORTH, CENTRE_Y + FAR, 80)]))
    box = (-FAR, FAR, CENTRE_Y - FAR, CENTRE_Y + FAR)
    grid_mesh(xs, ys, box, lambda x, y: (np.abs(x) < 60) & (y > SOUTH) & (y < NORTH)).write(folder / "far.obj")
    save(paint(*box, 4096), folder / "far.jpg")
    items.append({"name": "far_terrain", "mesh": "far", "texture": "far.jpg", "roughness": 1.0})

    # Coarse collision surface, so that an emergency landing meets real ground.
    grid_mesh(np.linspace(-60, 60, 31), np.linspace(SOUTH, NORTH, 126), box).write(folder / "collision.obj")

    foliage_palette(folder / "foliage.png")
    for k, tall in enumerate(TREE_HEIGHTS):
        (broadleaf(k + 1, tall) if k < 3 else conifer(k + 1, tall)).write(folder / f"tree_{k}.obj")
    for k, (x, y, kind, scale, yaw) in enumerate(scatter_trees()):
        items.append({"name": f"tree_{k}", "mesh": f"tree_{kind}", "texture": "foliage.png", "roughness": 0.9,
                      "pose": [x, y, float(height(x, y)), yaw], "scale": scale, "trunk": 0.3 * scale})

    random = np.random.default_rng(12)
    triangles, normals, uvs = [], [], []
    while len(uvs) < 5200:
        x, y = random.uniform(-FAR, FAR), random.uniform(CENTRE_Y - FAR, CENTRE_Y + FAR)
        away = math.hypot(max(abs(x) - 70, 0), max(abs(y - CENTRE_Y) - 330, 0))
        chance = 0.02 + smooth(away, 110, 260) * smooth(float(fractal(np.array([x]), np.array([y]), 130, 3, 55)[0]), 0.36, 0.55)
        if away < 6 or random.random() > chance:
            continue
        dark = random.random() < 0.6
        t, n = far_tree(random, x, y, float(height(x, y)) - 0.8, random.uniform(9, 17), dark)
        triangles += t
        normals += n
        cell = (random.integers(0, 16) + 0.5) / 16
        uvs.append(np.tile([cell, (2.5 if dark else random.integers(0, 2) + 0.5) / 4], (len(t), 3, 1)))
    Mesh().add(triangles, np.concatenate(uvs), normals).write(folder / "far_trees.obj")
    items.append({"name": "far_trees", "mesh": "far_trees", "texture": "foliage.png", "roughness": 1.0, "no_shadow": True})

    # Grass tufts around the pads, where the camera gets close to the ground.
    count = 15000
    angle, radius = random.uniform(0, 6.28, count), 6.0 + 34 * random.random(count) ** 0.8
    x, y = radius * np.cos(angle), radius * np.sin(angle)
    keep = np.abs(x - road_x(y)) > 2.4
    x, y = x[keep], y[keep]
    z = height(x, y)
    tuft = Mesh()
    for _ in range(6):
        lean = random.normal(0, 0.10, (len(x), 2))
        side = random.normal(0, 0.022, (len(x), 2))
        root = np.stack([x, y], -1) + random.normal(0, 0.07, (len(x), 2))
        tip = np.column_stack([root + lean, z + random.uniform(0.10, 0.34, len(x))])
        a, b = np.column_stack([root - side, z - 0.03]), np.column_stack([root + side, z - 0.03])
        tuft.add(np.stack([a, b, tip], 1), leaf_uv(random, len(x), 1), np.tile([0.0, 0, 1], (len(x), 3, 1)))
    tuft.write(folder / "tufts.obj")
    items.append({"name": "tufts", "mesh": "tufts", "texture": "foliage.png", "roughness": 1.0, "no_shadow": True})

    for kind in ("house", "barn"):
        facade(folder / f"{kind}.jpg", kind)
        building(kind).write(folder / f"{kind}.obj")
    for k, (x, y, yaw, kind) in enumerate(HOUSES):
        size = [11, 7.5, 5] if kind == "house" else [14, 9, 6]
        items.append({"name": f"building_{k}", "mesh": kind, "texture": f"{kind}.jpg", "roughness": 0.85,
                      "pose": [x, y, float(height(x, y)), yaw], "box": size})

    slab = Mesh().quad((-4, -4, 0.03), (4, -4, 0.03), (4, 4, 0.03), (-4, 4, 0.03))
    for a, b in (((-4, -4), (4, -4)), ((4, -4), (4, 4)), ((4, 4), (-4, 4)), ((-4, 4), (-4, -4))):
        slab.quad((*a, -0.3), (*b, -0.3), (*b, 0.03), (*a, 0.03), ((0, 0), (0.1, 0), (0.1, 0.02), (0, 0.02)))
    slab.write(folder / "pad.obj")
    for (x, y), name, letter in zip(SITES, ("home_pad", "alternate_pad"), "HA"):
        pad_texture(folder / f"{name}.jpg", letter)
        items.append({"name": name, "mesh": "pad", "texture": f"{name}.jpg", "roughness": 0.8,
                      "pose": [x, y, 0.0, 0.0], "slab": [8, 8, 0.33]})

    poles = Mesh()
    for y in np.arange(-30, 460, 45.0):
        x = float(road_x(y)) - 5.5
        z = float(height(x, y))
        tube(poles, (x, y, z - 0.5), (x, y, z + 7.5), 0.13, 0.09, [0.53, 0.875], 8)
        tube(poles, (x - 0.9, y, z + 7.0), (x + 0.9, y, z + 7.0), 0.06, 0.06, [0.53, 0.875], 5)
        if y + 45 < 460:
            x2 = float(road_x(y + 45)) - 5.5
            z2 = float(height(x2, y + 45))
            for side in (-0.8, 0.8):
                s = np.linspace(0, 1, 11)
                line = np.column_stack([x + side + s * (x2 - x), y + s * 45, z + 7.1 + s * (z2 - z) - 3.2 * s * (1 - s)])
                for p, q in zip(line[:-1], line[1:]):
                    tube(poles, p, q, 0.012, 0.012, [0.03, 0.625], 3)
    poles.write(folder / "poles.obj")
    items.append({"name": "power_line", "mesh": "poles", "texture": "foliage.png", "roughness": 0.9})

    sky_dome(folder)
    (folder / "scene.json").write_text(json.dumps(items))
    (folder / "VERSION").write_text(VERSION)


def scene_sdf(folder: Path) -> str:
    """Return the SDF models for the generated scene."""
    parts = []
    for item in json.loads((folder / "scene.json").read_text()):
        x, y, z, yaw = item.get("pose", [0, 0, 0, 0])
        scale = item.get("scale", 1.0)
        collision = ""
        if "box" in item:
            sx, sy, sz = item["box"]
            collision = (f'<collision name="c"><pose>0 0 {sz / 2 - 0.5} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}'
                         "</size></box></geometry></collision>")
        elif "slab" in item:
            sx, sy, sz = item["slab"]
            collision = (f'<collision name="c"><pose>0 0 {0.03 - sz / 2} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}'
                         "</size></box></geometry></collision>")
        elif "trunk" in item:
            collision = (f'<collision name="c"><pose>0 0 4 0 0 0</pose><geometry><cylinder><radius>{item["trunk"]:.2f}'
                         "</radius><length>8</length></cylinder></geometry></collision>")
        shadow = "<cast_shadows>false</cast_shadows>" if item.get("no_shadow") else ""
        parts.append(
            f'<model name="{item["name"]}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>'
            f'<link name="l">{collision}<visual name="v">{shadow}<geometry><mesh><uri>{folder}/{item["mesh"]}.obj</uri>'
            f"<scale>{scale:.3f} {scale:.3f} {scale:.3f}</scale></mesh></geometry><material><double_sided>true</double_sided>"
            f"<diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular><pbr><metal><albedo_map>{folder}/{item['texture']}</albedo_map>"
            f"<roughness>{item['roughness']}</roughness><metalness>0</metalness></metal></pbr></material></visual></link></model>"
        )
    parts.append(
        '<model name="terrain_collision"><static>true</static><link name="l"><collision name="c"><geometry><mesh>'
        f"<uri>{folder}/collision.obj</uri></mesh></geometry></collision></link></model>"
    )
    parts.append(
        '<model name="sky"><static>true</static><pose>0 210 0 0 0 0</pose><link name="l"><visual name="v">'
        f"<cast_shadows>false</cast_shadows><geometry><mesh><uri>{folder}/sky.obj</uri></mesh></geometry><material>"
        "<double_sided>true</double_sided><diffuse>0 0 0 1</diffuse><specular>0 0 0 1</specular><emissive>1 1 1 1</emissive>"
        f"<pbr><metal><emissive_map>{folder}/sky.jpg</emissive_map><roughness>1</roughness><metalness>0</metalness></metal></pbr>"
        "</material></visual></link></model>"
    )
    return "\n".join(parts)


def ensure(folder: Path) -> Path:
    """Generate the scene once and reuse it while the generator is unchanged."""
    marker = folder / "VERSION"
    if not marker.is_file() or marker.read_text() != VERSION:
        print(f"Generating the valley world in {folder} (once, about two minutes)...", flush=True)
        generate(folder)
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    ensure(parser.parse_args().output.resolve())
