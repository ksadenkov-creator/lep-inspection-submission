"""Подготовка мира Gazebo и карты ArUco из одной сетки."""

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2


MAP_LIMIT = 15
MARKER_SIZE = 0.42
TAKEOFF_MARKER_SIZE = 0.09
TAKEOFF_MARKER_X = -0.055
MARKER_Z = 0.002
DICTIONARY = "4X4_1000"


def marker_grid():
    coordinates = [
        (x, y)
        for y in range(-MAP_LIMIT, MAP_LIMIT + 1)
        for x in range(-MAP_LIMIT, MAP_LIMIT + 1)
    ]
    return [
        # Штатная нижняя камера Clover2 смещена от центра корпуса.
        {"id": marker_id, "x": TAKEOFF_MARKER_X if (x, y) == (0, 0) else x,
         "y": y, "z": MARKER_Z,
         "size": TAKEOFF_MARKER_SIZE if (x, y) == (0, 0) else MARKER_SIZE, "yaw": 0.0}
        for marker_id, (x, y) in enumerate(coordinates)
    ]


def write_maps(markers, output_dir):
    maps = {
        "frame_id": "aruco_map",
        "dictionary": DICTIONARY,
        "bounds": {"min_x": -MAP_LIMIT, "max_x": MAP_LIMIT,
                   "min_y": -MAP_LIMIT, "max_y": MAP_LIMIT},
        "markers": markers,
    }
    (output_dir / "aruco_map.json").write_text(json.dumps(maps, indent=2) + "\n")
    # Clover2 использует map, запуск добавляет совпадающую систему aruco_map.
    lines = ["name: line_inspection", "frame_id: map", f"dict: {DICTIONARY}",
             f"default_size: {MARKER_SIZE}", "markers:"]
    for marker in markers:
        lines.extend([
            f"  - id: {marker['id']}",
            f"    frame_id: map_aruco_{marker['id']}",
            f"    size: {marker['size']}",
            f"    pose: {{x: {marker['x']}, y: {marker['y']}, z: {marker['z']}, "
            f"rot: {{yaw: {marker['yaw']}}}}}",
        ])
    (output_dir / "aruco_map.yaml").write_text("\n".join(lines) + "\n")


def write_marker_meshes(markers, output_dir):
    """Собирает два плоских меша маркеров для обеих версий Ogre."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    black_cells = []
    white_cells = []
    for marker in markers:
        pattern = draw(dictionary, marker["id"], 6)
        pitch = marker["size"] / 6
        left = marker["x"] - marker["size"] / 2
        top = marker["y"] + marker["size"] / 2
        for row in range(-1, 7):
            for col in range(-1, 7):
                inner = 0 <= row < 6 and 0 <= col < 6
                cells = black_cells if inner and pattern[row, col] == 0 else white_cells
                cells.append((left + col * pitch, top - row * pitch, pitch))

    for name, cells in (("black", black_cells), ("white", white_cells)):
        mesh = output_dir / f"markers_{name}.obj"
        with mesh.open("w", encoding="ascii") as output:
            output.write(f"o markers_{name}\nvn 0 0 1\n")
            for index, (left, top, pitch) in enumerate(cells, start=0):
                right, bottom = left + pitch, top - pitch
                for x, y in ((left, bottom), (right, bottom), (right, top), (left, top)):
                    output.write(f"v {x:.7f} {y:.7f} {MARKER_Z:.7f}\n")
                a = 4 * index + 1
                output.write(f"f {a}//1 {a+1}//1 {a+2}//1\nf {a}//1 {a+2}//1 {a+3}//1\n")


def prepare_world(line_path, template_path, output_dir, render_engine):
    markers = marker_grid()
    line_world = ET.parse(line_path).getroot().find("world")
    tree = ET.parse(template_path)
    world = tree.getroot().find("world")
    if line_world is None or world is None or world.get("name") != "clover2_aruco":
        raise ValueError("Ожидался мир ЛЭП и штатный мир Clover2 clover2_aruco")

    output_dir.mkdir(parents=True, exist_ok=True)
    write_maps(markers, output_dir)
    write_marker_meshes(markers, output_dir)
    for child in list(world):
        if child.tag in ("model", "include", "light"):
            world.remove(child)
    for child in line_world:
        if child.tag in ("model", "light"):
            world.append(child)
    sensors = world.find("plugin[@filename='gz-sim-sensors-system']")
    if sensors is None:
        raise ValueError("В штатном мире отсутствует система Sensors")
    engine = sensors.find("render_engine")
    if engine is None:
        engine = ET.SubElement(sensors, "render_engine")
    engine.text = render_engine

    model = ET.SubElement(world, "model", name="inspection_aruco_field")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="field")
    for name, value in (("black", 0), ("white", 1)):
        visual = ET.SubElement(link, "visual", name=f"markers_{name}")
        ET.SubElement(visual, "cast_shadows").text = "false"
        mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = (output_dir / f"markers_{name}.obj").resolve().as_uri()
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "lighting").text = "false"
        rgba = f"{value} {value} {value} 1"
        for property_name in ("ambient", "diffuse", "emissive"):
            ET.SubElement(material, property_name).text = rgba
        ET.SubElement(material, "specular").text = "0 0 0 1"

    ET.indent(tree, space="  ")
    tree.write(output_dir / "line_aruco.sdf", encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("line_world", type=Path)
    parser.add_argument("template", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--render-engine", choices=["ogre", "ogre2"], default="ogre")
    args = parser.parse_args()
    prepare_world(args.line_world, args.template, args.output_dir, args.render_engine)


if __name__ == "__main__":
    main()
