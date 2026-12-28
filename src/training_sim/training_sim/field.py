"""由同一份场地尺寸生成 Gazebo 世界和导航地图。"""

import math
from random import Random
from xml.etree import ElementTree as ET

import yaml


COLORS = {
    "food": (0.12, 0.54, 0.16),
    "tool": (0.49, 0.50, 0.50),
    "instrument": (0.12, 0.26, 0.74),
    "medicine": (0.72, 0.045, 0.06),
}
YELLOW = (0.91, 0.75, 0.10)
RED = (0.75, 0.08, 0.055)
ORANGE = (0.88, 0.36, 0.07)


def element(parent, tag, value=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if value is not None:
        child.text = str(value)
    return child


def xyz(values):
    return " ".join(f"{v:.8g}" for v in values)


def material(visual, color, texture=None):
    mat = element(visual, "material")
    element(mat, "ambient", xyz((*color, 1)))
    element(mat, "diffuse", xyz((*color, 1)))
    element(mat, "specular", "0.08 0.08 0.08 1")
    if texture:
        metal = element(element(mat, "pbr"), "metal")
        element(metal, "albedo_map", texture.as_uri())
        element(metal, "metalness", 0)
        element(metal, "roughness", 0.9)


def geom(parent, shape, dimensions):
    g = element(element(parent, "geometry"), shape)
    if shape == "cylinder":
        element(g, "radius", dimensions[0])
        element(g, "length", dimensions[1])
    else:
        element(g, "size", xyz(dimensions))
        if shape == "plane":
            element(g, "normal", "0 0 1")


def part(link, name, shape, dimensions, color, pose=None, collision=True, texture=None):
    for kind in (("visual", "collision") if collision else ("visual",)):
        part = element(link, kind, name=f"{name}_{kind}")
        if pose:
            element(part, "pose", xyz(pose))
        geom(part, shape, dimensions)
        if kind == "visual":
            material(part, color, texture)
            if not collision:
                element(part, "cast_shadows", "false")


def model(world, name, position, static=True):
    m = element(world, "model", name=name)
    element(m, "static", str(static).lower())
    element(m, "pose", xyz((*position, 0, 0, 0)))
    return element(m, "link", name="body")


def block(world, name, center, size, color, collision=True):
    part(model(world, name, center), name, "box", size, color, collision=collision)


def walls_and_bars(cfg, gap):
    length, width = cfg["length"], cfg["width"]
    wall = cfg["wall_thickness"]
    entry = cfg["start_width"]
    height = cfg["wall_height"]
    yield "left_wall", (length / 2, width / 2 + wall / 2), (length + 2 * wall, wall), height
    yield "right_wall", (length / 2, -width / 2 - wall / 2), (length + 2 * wall, wall), height
    yield "far_wall", (length + wall / 2, 0), (wall, width), height
    for side in (-1, 1):
        yield f"start_wall_{side}", (-wall / 2, side * (width + entry) / 4), (wall, (width-entry)/2), height
        yield f"bar_{side}", (
            cfg["bar_x"], side * (gap + cfg["bar_width"]) / 2
        ), (cfg["bar_diameter"], cfg["bar_width"]), cfg["bar_height"]


def add_bar(world, name, x, y, cfg):
    width, height, diameter = (cfg[k] for k in ("bar_width", "bar_height", "bar_diameter"))
    link = model(world, name, (x, y, 0))
    radius = diameter / 2
    part(link, "rail", "cylinder", (radius, width), (0.18, 0.16, 0.09),
         (0, 0, height - radius, math.pi / 2, 0, 0))
    shades = [(0.98, 0.83, 0.07), (0.027, 0.025, 0.022)]
    for i in range(8):
        part(link, f"stripe_{i}", "cylinder", (radius + 0.0004, width / 8), shades[i % 2],
             (0, ((i + 0.5) / 8 - 0.5) * width, height - radius, math.pi / 2, 0, 0),
             collision=False)
    for side in (-1, 1):
        part(link, f"post_{side}", "cylinder", (0.018, height - radius), shades[0],
             (0, side * (width / 2 - 0.034), (height - radius) / 2, 0, 0, 0))


def add_cargo(world, index, x, y, label, cfg, labels):
    size = cfg["box_size"]
    link = model(world, f"cargo_{index}", (x, y, size / 2 + 0.001), static=False)
    inertial = element(link, "inertial")
    element(inertial, "mass", cfg["box_mass"])
    inertia = element(inertial, "inertia")
    for diagonal in ("ixx", "iyy", "izz"):
        element(inertia, diagonal, cfg["box_mass"] * size ** 2 / 6)
    element(link, "velocity_decay")
    part(link, "cardboard", "box", (size, size, size), (0.90, 0.89, 0.87))
    d = size / 2 + 0.0004
    poses = [
        (0, 0, d, 0, 0, 0), (0, 0, -d, math.pi, 0, 0),
        (d, 0, 0, math.pi / 2, 0, math.pi / 2),
        (-d, 0, 0, math.pi / 2, 0, -math.pi / 2),
        (0, d, 0, math.pi / 2, 0, math.pi),
        (0, -d, 0, math.pi / 2, 0, 0),
    ]
    for face, pose in enumerate(poses):
        part(link, f"label_{face}", "plane", (size, size), (1, 1, 1),
             pose, collision=False, texture=labels / f"{label}.png")


def world_document(cfg, gap, seed, labels):
    root = ET.Element("sdf", version="1.9")
    world = element(root, "world", name="training_room")
    physics = element(world, "physics", type="ignored", name="default")
    element(physics, "max_step_size", 0.002)
    element(physics, "real_time_factor", 1)
    for system in ("physics", "user-commands", "scene-broadcaster", "sensors", "imu"):
        class_name = "".join(part.capitalize() for part in system.split("-"))
        plugin = element(world, "plugin", filename=f"gz-sim-{system}-system",
                         name=f"gz::sim::systems::{class_name}")
        if system == "sensors":
            element(plugin, "render_engine", "ogre2")
    scene = element(world, "scene")
    element(scene, "ambient", "0.62 0.62 0.62 1")
    element(scene, "background", "0.23 0.26 0.31 1")
    element(scene, "shadows", "false")
    light = element(world, "light", name="daylight", type="directional")
    element(light, "pose", "0 0 8 0 0 0")
    element(light, "direction", "-0.2 0.35 -1")
    element(light, "diffuse", "0.85 0.85 0.85 1")
    element(light, "specular", "0.1 0.1 0.1 1")
    element(light, "cast_shadows", "false")

    x0, x1 = -cfg["start_length"], cfg["length"]
    block(world, "floor", ((x0 + x1) / 2, 0, -0.025), (x1 - x0, cfg["width"], 0.05), YELLOW)
    for name, (x, y), (length, width), height in walls_and_bars(cfg, gap):
        if name.startswith("bar_"):
            add_bar(world, name, x, y, cfg)
        else:
            block(world, name, (x, y, height / 2), (length, width, height), ORANGE)

    cx, cy = cfg["start_center"]
    for side in (-1, 1):
        for n in range(5):
            block(world, f"start_x_{side}_{n}", (cx - 0.32 + n * 0.16, cy + side * 0.50, 0.0003),
                  (0.095, 0.016, 0.0004), RED, collision=False)
        for n in range(6):
            block(world, f"start_y_{side}_{n}", (cx + side * 0.40, cy - 0.42 + n * 0.168, 0.0003),
                  (0.016, 0.095, 0.0004), RED, collision=False)

    near = list(cfg["near_order"])
    if sorted(near) != sorted(COLORS):
        raise ValueError("near_order must contain food, tool, instrument, medicine exactly once")
    far = list(near)
    Random(seed).shuffle(far)
    for row, (x, order) in enumerate(zip(cfg["storage_rows"], (near, far))):
        for col, (y, label) in enumerate(zip(cfg["storage_columns"], order)):
            i = row * 4 + col
            block(world, f"storage_{i}", (x, y, 0.0003), (cfg["box_size"], cfg["box_size"], 0.0004),
                  RED, collision=False)
            add_cargo(world, i, x, y, label, cfg, labels)
    for idx, (y, label) in enumerate(zip(cfg["zone_columns"], cfg["zone_order"])):
        block(world, f"zone_{idx}", (cfg["zone_x"], y, 0.0003), (cfg["zone_size"], cfg["zone_size"], 0.0004),
              COLORS[label], collision=False)
    return ET.ElementTree(root)


def write_map(cfg, gap, directory, include_bars=True):
    resolution = 0.02
    min_x, min_y = -1.0, -2.2
    nx, ny = 360, 220
    barriers = [b for b in walls_and_bars(cfg, gap) if include_bars or not b[0].startswith("bar_")]
    pixels = bytearray()
    for col_y in reversed(range(ny)):
        y = min_y + (col_y + 0.5) * resolution
        for col_x in range(nx):
            x = min_x + (col_x + 0.5) * resolution
            outside = (x < -cfg["start_length"] or x > cfg["length"] or
                       abs(y) > cfg["width"] / 2 or (x < 0 and abs(y) > cfg["start_width"] / 2))
            occupied = outside or any(
                abs(x - bx) <= w / 2 and abs(y - by) <= h / 2 for _, (bx, by), (w, h), _ in barriers
            )
            pixels.append(0 if occupied else 254)
    stem = "field" if include_bars else "localization"
    (directory / f"{stem}.pgm").write_bytes(f"P5\n{nx} {ny}\n255\n".encode() + pixels)
    path = directory / f"{stem}.yaml"
    path.write_text(yaml.safe_dump({
        "image": f"{stem}.pgm", "mode": "trinary", "resolution": resolution,
        "origin": [min_x, min_y, 0.0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196,
    }))
    return path


def prepare_field(config_file, labels, output, seed, gap):
    cfg = yaml.safe_load(config_file.read_text())
    if not 0.85 <= gap <= 1.05:
        raise ValueError("bar_gap must be between 0.85 m and 1.05 m")
    labels = labels.resolve()
    for label in COLORS:
        path = labels / f"{label}.png"
        if not path.is_file():
            raise FileNotFoundError(path)

    output.mkdir(parents=True, exist_ok=True)
    world = world_document(cfg, gap, seed, labels)
    ET.indent(world)
    world_path = output / "training_room.sdf"
    world.write(world_path, encoding="utf-8", xml_declaration=True)
    write_map(cfg, gap, output)
    write_map(cfg, gap, output, include_bars=False)
    return world_path, cfg

# 模块作用总结
# 1. 读取 field.yaml 中的场地尺寸、物资位置、放置区和挡杆参数。
# 2. 根据 seed 决定远排物资顺序，根据 gap 设置挡杆通道宽度。
# 3. 生成 Gazebo 使用的 training_room.sdf 世界文件。
# 4. 生成 field.yaml/field.pgm 和 localization.yaml/localization.pgm 地图文件。
# 5. prepare_field() 把生成的世界路径和场地配置返回给 sim.launch.py。
