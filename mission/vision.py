"""Распознавание опор и изоляторов по фронтальной камере."""

import json
import math
import sys
from collections import Counter, deque
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from models import INSULATOR_LENGTH, PLATE_CENTER, PLATE_SIZE, insulator_mount

STATES = {"black": "ok", "brown": "wear", "red": "defect"}
HALF = PLATE_SIZE / 2
PLATE = np.array([[-HALF, HALF, 0], [HALF, HALF, 0],
                  [HALF, -HALF, 0], [-HALF, -HALF, 0]], dtype=np.float64)
INSULATORS = np.array([
    (x, y, z - INSULATOR_LENGTH / 2)
    for x, y, z in (insulator_mount(number) for number in range(1, 5))
])


def rotation_matrix(quaternion):
    """Матрица поворота камеры относительно карты из кватерниона TF."""
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def blue_quads(hsv):
    mask = cv2.inRange(hsv, (95, 110, 75), (135, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < 36:
            continue
        hull = cv2.convexHull(contour)
        if area < 0.75 * cv2.contourArea(hull):
            continue
        quad = cv2.approxPolyDP(hull, 0.03 * cv2.arcLength(hull, True), True)
        if len(quad) == 4:
            yield quad.reshape(4, 2).astype(np.float64)


def map_points(local, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return local @ rotation.T + (x, y, 0)


def plate_geometry():
    # Оси таблички «вправо, вверх, наружу» переводим в оси опоры.
    return PLATE[:, (2, 0, 1)] + PLATE_CENTER


@dataclass
class Camera:
    matrix: np.ndarray
    distortion: np.ndarray
    rotation: np.ndarray
    center: np.ndarray

    def project(self, world):
        optical = (world - self.center) @ self.rotation
        if np.any(optical[:, 2] <= 0):
            return None
        return cv2.projectPoints(
            optical, np.zeros(3), np.zeros(3), self.matrix, self.distortion
        )[0].reshape(-1, 2)


def ordered_corners(quad, camera):
    """Упорядочивает углы по вертикали карты на изображении."""
    center = camera.center + 4 * camera.rotation[:, 2]
    reference = camera.project(np.array([center, center + (0, 0, 0.5)]))
    up = reference[1] - reference[0]
    if np.linalg.norm(up) < 0.01:
        return None
    right = np.array([-up[1], up[0]])
    by_height = quad[np.argsort(quad @ up)]
    bottom = by_height[:2]
    top = by_height[2:]
    bottom = bottom[np.argsort(bottom @ right)]
    top = top[np.argsort(top @ right)]
    return np.array([top[0], top[1], bottom[1], bottom[0]])


def refine_pose(corners, camera, pose):
    """Уточняет координаты и поворот опоры по углам таблички."""
    geometry = plate_geometry()
    pose = np.asarray(pose, dtype=np.float64)
    increments = np.eye(3) * 0.001
    for _ in range(6):
        projected = camera.project(map_points(geometry, pose))
        if projected is None:
            return None
        residual = (corners - projected).ravel()
        jacobian = np.column_stack([
            (camera.project(map_points(geometry, pose + delta)) - projected).ravel() / 0.001
            for delta in increments
        ])
        step = np.linalg.lstsq(jacobian, residual, rcond=None)[0]
        if np.linalg.norm(step) > 0.6:
            return None
        pose += step
        if np.linalg.norm(step) < 1e-4:
            break
    projected = camera.project(map_points(geometry, pose))
    if projected is None:
        return None
    error = np.sqrt(np.mean(np.sum((projected - corners)**2, axis=1)))
    if error > 2.0:
        return None
    return pose, float(error)


def estimate_tower(quad, camera):
    corners = ordered_corners(quad, camera)
    if corners is None:
        return None
    count, orientations, translations, _ = cv2.solvePnPGeneric(
        PLATE, corners, camera.matrix, camera.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    poses = []
    for rvec, tvec in zip(orientations[:count], translations[:count]):
        if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
            continue
        plate = camera.center + camera.rotation @ tvec.ravel()
        basis = camera.rotation @ cv2.Rodrigues(rvec)[0]
        if abs(plate[2] - PLATE_CENTER[2]) > 0.35 or basis[2, 1] < 0.55:
            continue
        outward = basis[:, 2]
        if np.dot(outward, camera.center - plate) < 0:
            continue
        yaw = math.atan2(outward[1], outward[0])
        center = plate - PLATE_CENTER[0] * np.array([math.cos(yaw), math.sin(yaw), 0])
        refined = refine_pose(corners, camera, (center[0], center[1], yaw))
        if refined is None:
            continue
        pose, error = refined
        direction = np.array([math.cos(pose[2]), math.sin(pose[2])])
        toward_camera = camera.center[:2] - pose[:2]
        if np.dot(direction, toward_camera) > 0.20 * np.linalg.norm(toward_camera):
            poses.append((pose, error))
    return min(poses, key=lambda result: result[1]) if poses else None


def classify_insulator(hsv, camera, world_center):
    """Сравнивает цвет изолятора с фоном по обеим сторонам."""
    center = np.asarray(world_center)
    toward_camera = camera.center[:2] - center[:2]
    distance = np.linalg.norm(toward_camera)
    if distance < 0.4:
        return None
    sideways = np.r_[[-toward_camera[1], toward_camera[0]] / distance, 0]
    across = np.linspace(-0.027, 0.027, 7)
    vertical = np.linspace(-0.046, 0.056, 13)
    grid = np.array([
        center + across_offset * sideways + (0, 0, height)
        for across_offset in np.r_[across, -0.084, 0.084]
        for height in vertical
    ])
    projected = camera.project(grid)
    if projected is None or np.ptp(projected[:len(across) * len(vertical)], axis=0).max() < 5:
        return None
    pixels = np.rint(projected).astype(int)
    if (pixels.min() < 0 or pixels[:, 0].max() >= hsv.shape[1]
            or pixels[:, 1].max() >= hsv.shape[0]):
        return None
    samples = hsv[pixels[:, 1], pixels[:, 0]].reshape(-1, len(vertical), 3)
    hue, saturation, value = samples[:-2].reshape(-1, 3).T
    red = (saturation > 115) & (value > 40) & ((hue <= 7) | (hue >= 174))
    brown = (saturation > 94) & (value > 36) & (hue > 7) & (hue <= 28)
    if max(red.mean(), brown.mean()) > 0.22:
        return "red" if red.sum() >= brown.sum() else "brown"
    dark = (saturation < 95) & (value < 70)
    surround = np.median(samples[-2:, :, 2])
    if dark.mean() >= 0.37 and np.median(value[dark]) + 25 < surround:
        return "black"
    return None


@dataclass
class Tower:
    id: str
    samples: deque = field(default_factory=lambda: deque(maxlen=18))
    colors: list = field(default_factory=lambda: [deque(maxlen=14) for _ in range(4)])

    @property
    def pose(self):
        poses = np.stack(self.samples)
        yaw = math.atan2(np.sin(poses[:, 2]).sum(), np.cos(poses[:, 2]).sum())
        return *np.median(poses[:, :2], axis=0), yaw

    def confirmed_colors(self):
        for number, votes in enumerate(self.colors, 1):
            if votes:
                color, count = Counter(votes).most_common(1)[0]
                if count >= 2 and count / len(votes) >= 0.6:
                    yield number, color


def run():
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformException, TransformListener

    class VisionNode(Node):
        def __init__(self):
            super().__init__("power_line_vision")
            self.declare_parameter("camera_frame", "front_camera_optical")
            self.bridge = CvBridge()
            self.tf = Buffer(node=self)
            self.tf_listener = TransformListener(self.tf, self)
            self.model = None
            self.images = deque(maxlen=10)
            self.towers = []
            self.create_subscription(CameraInfo, "/front_camera/camera_info", self.camera_info,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, "/front_camera/image_raw", self.save_image,
                                     qos_profile_sensor_data)
            snapshot_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.results = self.create_publisher(String, "/insulators", snapshot_qos)
            self.detections = self.create_publisher(String, "/mission/pylons", snapshot_qos)
            self.reset_service = self.create_service(Trigger, "/mission/reset_vision", self.reset)
            self.create_timer(0.10, self.process_image)
            self.publish()

        def reset(self, _request, response):
            self.towers.clear()
            self.images.clear()
            self.publish()
            response.success = True
            response.message = "Vision observations cleared"
            return response

        def camera_info(self, message):
            matrix = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
            if matrix[0, 0] > 0 and matrix[1, 1] > 0:
                self.model = matrix, np.asarray(message.d, dtype=np.float64)

        def save_image(self, message):
            self.images.append(message)

        def process_image(self):
            if not self.images or self.model is None:
                return
            frame = self.get_parameter("camera_frame").value
            for index in range(len(self.images) - 1, -1, -1):
                message = self.images[index]
                try:
                    tf = self.tf.lookup_transform("aruco_map", frame,
                                              Time.from_msg(message.header.stamp)).transform
                except TransformException:
                    continue
                break
            else:
                return
            for _ in range(index + 1):
                self.images.popleft()
            q = tf.rotation
            t = tf.translation
            camera = Camera(*self.model, rotation_matrix((q.x, q.y, q.z, q.w)),
                            np.array([t.x, t.y, t.z]))
            hsv = cv2.cvtColor(self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8"),
                               cv2.COLOR_BGR2HSV)
            visible = set()
            for corners in blue_quads(hsv):
                result = estimate_tower(corners, camera)
                if result is None:
                    continue
                pose, _ = result
                if not (-15 <= pose[0] <= 15 and -15 <= pose[1] <= 15):
                    continue
                tower = self.associate(pose)
                tower.samples.append(pose)
                self.sample_colors(tower, pose, hsv, camera)
                visible.add(tower.id)
            updated = bool(visible)
            for tower in self.towers:
                if tower.id in visible or len(tower.samples) < 3:
                    continue
                x, y, yaw = tower.pose
                relative = camera.center[:2] - (x, y)
                facing = np.array([math.cos(yaw), math.sin(yaw)])
                if np.linalg.norm(relative) < 3.0 and np.dot(relative, facing) < -0.75:
                    updated = self.sample_colors(tower, tower.pose, hsv, camera,
                                                 missing_only=True) or updated
            if updated:
                self.publish()

        @staticmethod
        def sample_colors(tower, pose, hsv, camera, missing_only=False):
            confirmed = dict(tower.confirmed_colors()) if missing_only else {}
            updated = False
            for number, center in enumerate(map_points(INSULATORS, pose), 1):
                if number in confirmed:
                    continue
                color = classify_insulator(hsv, camera, center)
                if color is not None:
                    tower.colors[number - 1].append(color)
                    updated = True
            return updated

        def associate(self, pose):
            if self.towers:
                closest = min(self.towers, key=lambda tower: math.dist(pose[:2], tower.pose[:2]))
                if math.dist(pose[:2], closest.pose[:2]) <= 0.45:
                    return closest
            tower = Tower(f"pylon_{len(self.towers) + 1}")
            self.towers.append(tower)
            return tower

        def publish(self):
            pylons, insulators = [], []
            for tower in self.towers:
                if len(tower.samples) < 2:
                    continue
                x, y, yaw = (round(float(value), 4) for value in tower.pose)
                location = {"pylon_id": tower.id, "x": x, "y": y}
                colors = list(tower.confirmed_colors())
                pylons.append(dict(location, front_yaw=yaw, observed=[n for n, _ in colors]))
                insulators.extend(dict(location, number=n, color=c, state=STATES[c])
                                  for n, c in colors)
            self.results.publish(String(data=json.dumps(
                {"frame_id": "aruco_map", "insulators": insulators}
            )))
            self.detections.publish(String(data=json.dumps(
                {"frame_id": "aruco_map", "pylons": pylons}
            )))

    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run()
