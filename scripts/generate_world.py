#!/usr/bin/env python3
"""Генерация мира Gazebo, схемы проводов и эталона."""

import argparse
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from models import build_insulator, build_pylon, build_wire, insulator_mount, insulator_tip


MAP_HALF_WIDTH = 15.0
MODEL_MARGIN = 0.85
FRAME = "aruco_map"
STATES = {"black": "ok", "brown": "wear", "red": "defect"}
POSITIONS = range(1, 5)


def choose_line(rng):
    """Выбирает центры трёх опор на прямой и общий поворот."""
    for _ in range(100):
        direction = rng.uniform(-math.pi, math.pi)
        axis_x, axis_y = math.cos(direction), math.sin(direction)
        side = rng.choice((-1, 1))
        normal_x, normal_y = -side * axis_y, side * axis_x

        # Оставляем у начала координат свободную зону взлёта.
        offset = rng.uniform(3.5, 4.5)
        shift = rng.uniform(-0.65, 0.65)
        middle_x = offset * normal_x + shift * axis_x
        middle_y = offset * normal_y + shift * axis_y
        total = rng.uniform(5.0, 10.0)
        first_span = rng.uniform(2.0, total - 2.0)
        centers = [
            (middle_x + distance * axis_x, middle_y + distance * axis_y)
            for distance in (-first_span, 0.0, total - first_span)
        ]
        if all(
            max(abs(x), abs(y)) + MODEL_MARGIN <= MAP_HALF_WIDTH
            for x, y in centers
        ):
            # Таблички смотрят вдоль ЛЭП, траверсы идут поперёк.
            front = rng.choice((-1, 1))
            if front < 0:
                centers.reverse()
            return centers, math.atan2(front * axis_y, front * axis_x)
    raise RuntimeError("Unable to place the power line inside the ArUco map")


def world_point(local, center, yaw):
    x, y, z = local
    c, s = math.cos(yaw), math.sin(yaw)
    return center[0] + c * x - s * y, center[1] + s * x + c * y, z


def gazebo_world():
    sdf = ET.Element("sdf", version="1.9")
    world = ET.SubElement(sdf, "world", name="default")
    physics = ET.SubElement(world, "physics", name="clover_physics", type="ode")
    ET.SubElement(physics, "max_step_size").text = "0.004"
    ET.SubElement(physics, "real_time_update_rate").text = "250"

    sun = ET.SubElement(world, "light", name="sun", type="directional")
    ET.SubElement(sun, "pose").text = "0 0 10 0 0 0"
    ET.SubElement(sun, "cast_shadows").text = "true"
    ET.SubElement(sun, "diffuse").text = "0.8 0.8 0.8 1"
    ET.SubElement(sun, "specular").text = "0.2 0.2 0.2 1"
    ET.SubElement(sun, "direction").text = "-0.5 0.1 -0.9"

    ground = ET.SubElement(world, "model", name="ground_plane")
    ET.SubElement(ground, "static").text = "true"
    ET.SubElement(ground, "pose").text = "0 0 -0.05 0 0 0"
    link = ET.SubElement(ground, "link", name="ground_link")
    collision = ET.SubElement(link, "collision", name="ground_collision")
    visual = ET.SubElement(link, "visual", name="ground_visual")
    for part in (collision, visual):
        geometry = ET.SubElement(part, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = "100 100 0.1"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.56 0.56 0.56 1"
    ET.SubElement(material, "diffuse").text = "0.75 0.75 0.75 1"
    return sdf, world


def build(seed):
    rng = random.Random(seed)
    centers, yaw = choose_line(rng)
    colors = list(STATES) + rng.choices(list(STATES), k=9)
    rng.shuffle(colors)
    sdf, world = gazebo_world()

    pylons = []
    for index, center in enumerate(centers, start=1):
        x, y = center
        name = f"pylon_{index}"
        world.append(build_pylon(name, (x, y, 0.0, 0.0, 0.0, yaw)))
        insulators = []
        for number in POSITIONS:
            color = colors.pop()
            mount = world_point(insulator_mount(number), center, yaw)
            pose = (*mount, 0.0, 0.0, yaw)
            world.append(build_insulator(f"{name}_insulator_{number}", pose, color))
            insulators.append({"number": number, "color": color, "state": STATES[color]})
        pylons.append(
            {"id": name, "x": x, "y": y, "front_yaw": yaw, "insulators": insulators}
        )

    wires = []
    for index, (first, second) in enumerate(zip(centers, centers[1:]), start=1):
        for number in POSITIONS:
            tip = insulator_tip(number)
            start = world_point(tip, first, yaw)
            end = world_point(tip, second, yaw)
            world.append(build_wire(f"span_{index}_wire_{number}", start, end))
            wires.append({"start": start, "end": end})

    return sdf, {"frame_id": FRAME, "wires": wires}, {
        "frame_id": FRAME,
        "seed": seed,
        "pylons": pylons,
    }


def indent_xml(element, level=0):
    """Добавляет отступы XML в том числе в Python 3.8."""
    if len(element):
        element.text = "\n" + "  " * (level + 1)
        for child in element:
            indent_xml(child, level + 1)
            child.tail = "\n" + "  " * (level + 1)
        element[-1].tail = "\n" + "  " * level


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, help="Reuse a previous world seed")
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "data")
    args = parser.parse_args()
    seed = args.seed
    if seed is None:
        seed = random.SystemRandom().randrange(2**63)
    sdf, wires, ground_truth = build(seed)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    indent_xml(sdf)
    ET.ElementTree(sdf).write(
        str(args.output_dir / "line.world"), encoding="utf-8", xml_declaration=True
    )
    for filename, data in (("wires.json", wires), ("ground_truth.json", ground_truth)):
        (args.output_dir / filename).write_text(
            json.dumps(data, indent=2) + "\n", encoding="utf-8"
        )
    print(f"Generated {args.output_dir / 'line.world'} (seed {seed})")


if __name__ == "__main__":
    main()
