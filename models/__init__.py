"""Модели опоры, изолятора и провода для Gazebo."""

import math
import xml.etree.ElementTree as ET


INSULATOR_LENGTH = 0.15
INSULATOR_DIAMETER = 0.10
PLATE_CENTER = (0.25, 0.0, 0.60)
PLATE_SIZE = 0.20

_MOUNTS = {
    1: (0.0, 0.60, 1.20),
    2: (0.0, -0.60, 1.20),
    3: (0.0, -0.60, 0.90),
    4: (0.0, 0.60, 0.90),
}
_INSULATOR_COLORS = {
    "black": (0.025, 0.025, 0.025),
    "brown": (0.43, 0.19, 0.075),
    "red": (0.80, 0.035, 0.025),
}
_STEEL = (0.46, 0.49, 0.52)
_JOINT = (0.37, 0.40, 0.43)
_CABLE = (0.19, 0.20, 0.23)
_BLUE = (0.025, 0.14, 0.95)
_CORNERS = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def insulator_mount(number):
    """Точка подвеса изолятора по его номеру."""
    return _MOUNTS[number]


def insulator_tip(number):
    """Нижний конец изолятора для присоединения провода."""
    x, y, z = insulator_mount(number)
    return x, y, round(z - INSULATOR_LENGTH, 9)


def _element(parent, tag, body=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if body is not None:
        node.text = body
    return node


def _numbers(values):
    return " ".join(f"{value:.9g}" for value in values)


def _static_model(name, pose):
    model = ET.Element("model", {"name": name})
    _element(model, "static", "true")
    _element(model, "pose", _numbers(pose))
    return model, _element(model, "link", name="structure")


def _part(link, name, pose, shape, dimensions, color, collision=False):
    for kind in ("visual", "collision") if collision else ("visual",):
        part = _element(link, kind, name=name)
        _element(part, "pose", _numbers(pose))
        geometry = _element(part, "geometry")
        primitive = _element(geometry, shape)
        for field, value in dimensions.items():
            _element(primitive, field, _numbers(value))
        if kind == "visual":
            material = _element(part, "material")
            for component in ("ambient", "diffuse"):
                _element(material, component, _numbers((*color, 1.0)))
            _element(material, "specular", "0.025 0.025 0.025 1")


def _box(link, name, center, size, color, collision=False):
    _part(link, name, (*center, 0, 0, 0), "box", {"size": size}, color, collision)


def _rod(link, name, start, end, radius, color, collision=False):
    dx, dy, dz = (end[index] - start[index] for index in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length <= 0:
        raise ValueError(f"{name}: rod endpoints must be distinct")
    center = tuple((first + last) / 2 for first, last in zip(start, end))
    pitch = math.atan2(math.hypot(dx, dy), dz)
    yaw = math.atan2(dy, dx)
    _part(
        link, name, (*center, 0, pitch, yaw), "cylinder",
        {"radius": (radius,), "length": (length,)}, color, collision,
    )


def _corner(index, height):
    x_sign, y_sign = _CORNERS[index]
    half_width = 0.256 - (height - 0.02) * 0.176 / 1.46
    return (x_sign * half_width, y_sign * half_width, height)


def _build_frame(link):
    for index in range(4):
        x, y, _ = _corner(index, 0.02)
        _box(link, f"foot_{index}", (x, y, 0.010), (0.088, 0.088, 0.020),
             _JOINT, collision=True)
        _rod(link, f"leg_{index}", _corner(index, 0.018), _corner(index, 1.48),
             0.020, _STEEL, collision=True)

    levels = (0.055, 0.35, 0.65, 0.91, 1.21, 1.48)
    for face in range(4):
        next_corner = (face + 1) % 4
        for level_index, height in enumerate(levels):
            _rod(link, f"tie_{face}_{level_index}", _corner(face, height),
                 _corner(next_corner, height), 0.013, _STEEL)
        for level_index, (bottom, top) in enumerate(zip(levels, levels[1:])):
            if level_index % 2:
                first, second = next_corner, face
            else:
                first, second = face, next_corner
            _rod(link, f"diagonal_{face}_{level_index}", _corner(first, bottom),
                 _corner(second, top), 0.011, _STEEL)

    _box(link, "top_plate", (0, 0, 1.49), (0.20, 0.20, 0.02), _STEEL, collision=True)


def _build_crossarms(link):
    for number, (x, tip_y, top) in _MOUNTS.items():
        direction = math.copysign(1, tip_y)
        for edge in (-1, 1):
            side = f"{number}_{'front' if edge > 0 else 'back'}"
            frame = _corner(0, top)
            lower_frame = _corner(0, top - 0.16)
            beam_root = (edge * frame[0], direction * frame[1], top)
            brace_root = (edge * lower_frame[0], direction * lower_frame[1], top - 0.16)
            brace_top = (edge * 0.035, direction * 0.52, top)
            _rod(link, f"arm_{side}", beam_root, brace_top, 0.018, _STEEL, collision=True)
            _rod(link, f"brace_{side}", brace_root, brace_top, 0.013, _STEEL)
            _rod(link, f"arm_end_{side}", brace_top, (x, tip_y - direction * 0.02, top),
                 0.015, _STEEL)
            _box(link, f"upper_gusset_{side}", beam_root, (0.060, 0.025, 0.070), _JOINT)
            _box(link, f"lower_gusset_{side}", brace_root, (0.056, 0.022, 0.060), _JOINT)

        _rod(link, f"mount_{number}", (x, tip_y - direction * 0.045, top),
             (x, tip_y, top), 0.017, _JOINT)


def _build_front_plate(link):
    x, y, z = PLATE_CENTER
    depth = 0.014
    _box(link, "plate_gray_backing", (x - depth / 2 - 0.00015, y, z),
         (depth, PLATE_SIZE, PLATE_SIZE), _JOINT, collision=True)
    _part(link, "plate_blue_face", (x, y, z, 0, 0, 0), "plane",
          {"normal": (1, 0, 0), "size": (PLATE_SIZE, PLATE_SIZE)}, _BLUE)

    for index, rise in enumerate((-0.06, 0.06)):
        post_z = z + rise
        frame_x = _corner(0, post_z)[0]
        _rod(link, f"plate_crossbar_{index}", (frame_x, -frame_x, post_z),
             (frame_x, frame_x, post_z), 0.012, _JOINT)
        _rod(link, f"plate_support_{index}", (frame_x, 0, post_z),
             (x - depth / 2, 0, post_z), 0.015, _JOINT)


def build_pylon(name, pose):
    """Строит опору с заданными положением и ориентацией."""
    model, link = _static_model(name, pose)
    _build_frame(link)
    _build_crossarms(link)
    _build_front_plate(link)
    return model


def build_insulator(name, pose, color):
    """Строит изолятор от верхней точки подвеса."""
    paint = _INSULATOR_COLORS[color]
    model, link = _static_model(name, pose)
    _rod(link, "core", (0, 0, 0), (0, 0, -INSULATOR_LENGTH), 0.022,
         paint, collision=True)
    for index, center in enumerate((0.027, 0.059, 0.091, 0.123)):
        _rod(link, f"shed_{index}", (0, 0, -(center - 0.009)), (0, 0, -(center + 0.009)),
             INSULATOR_DIAMETER / 2, paint)
    return model


def build_wire(name, start, end):
    """Строит прямой провод между двумя точками мира."""
    model, link = _static_model(name, (*start, 0, 0, 0))
    local_end = tuple(target - origin for origin, target in zip(start, end))
    _rod(link, "conductor", (0, 0, 0), local_end, 0.009, _CABLE)
    return model
