#!/usr/bin/env python3
"""Управление полётом вдоль ЛЭП в Gazebo."""

import json
import math
import threading
import time

from clover2 import Clover2
from clover2.clients import NavigationTimeoutError
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong
import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformException


FRAME = "aruco_map"
SURVEY_HEIGHT = 1.35
SPEED = 0.65
SIDELANE = 1.4
DISCOVERY_LANE = 2.15
DWELL = 0.85
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAVLINK_FORCE_DISARM = 21196.0


def direction(yaw):
    return math.cos(yaw), math.sin(yaw)


def bearing(start, target):
    return math.atan2(target[1] - start[1], target[0] - start[0])


def offset(point, axis, distance):
    return point[0] + distance * axis[0], point[1] + distance * axis[1]


def projection(point, origin, axis):
    return (point[0] - origin[0]) * axis[0] + (point[1] - origin[1]) * axis[1]


def line_geometry(pylons, home):
    points = [(pylon["x"], pylon["y"]) for pylon in pylons]
    center = points[0]
    axis = direction(pylons[0]["front_yaw"])
    if len(points) > 1:
        # По крайним опорам направление линии определяется точнее.
        ordered = sorted(points, key=lambda point: projection(point, center, axis))
        first, last = ordered[0], ordered[-1]
        if math.dist(first, last) > 1.0:
            axis = direction(bearing(first, last))
    side = (-axis[1], axis[0])
    if projection(home, center, side) < 0:
        side = (-side[0], -side[1])
    origin = offset(center, axis, projection(home, center, axis))
    return origin, axis, side


class Interrupted(Exception):
    """Миссия прервана оператором."""


class FlightMission(Node):
    def __init__(self, drone, context):
        super().__init__("lep_flight", context=context)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status = self.create_publisher(String, "/mission/status", qos)
        self.create_subscription(String, "/mission/pylons", self.pylons_received, qos)
        self.create_subscription(
            Clock, "/clock", self.clock_received, rclpy.qos.qos_profile_sensor_data
        )
        self.create_subscription(
            State, "/mavros/state", self.fcu_received, rclpy.qos.qos_profile_sensor_data
        )
        self.create_service(Trigger, "/mission/start", self.start_requested)
        self.create_service(Trigger, "/mission/stop", self.stop_requested)
        self.create_service(Trigger, "/mission/kill", self.kill_requested)
        self.reset = self.create_client(Trigger, "/mission/reset_vision")
        self.kill_client = self.create_client(CommandLong, "/mavros/cmd/command")
        self.lock = threading.Lock()
        self.interrupt = threading.Event()
        self.kill = threading.Event()
        self.active = False
        self.pylons = []
        self.last_clock = 0.0
        self.fcu_connection = (False, 0.0)
        self.worker = None
        self.drone = drone
        self.goal = None
        self.landing_requested = False
        self.report("idle", "Готов к запуску в Gazebo")

    def clock_received(self, _message):
        self.last_clock = time.monotonic()

    def fcu_received(self, message):
        self.fcu_connection = (message.connected, time.monotonic())

    def pylons_received(self, message):
        try:
            snapshot = json.loads(message.data)
            if snapshot.get("frame_id") != FRAME:
                return
            pylons = snapshot["pylons"]
            if any(
                not all(math.isfinite(pylon[key]) for key in ("x", "y", "front_yaw"))
                for pylon in pylons
            ):
                return
        except (AttributeError, KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.pylons = pylons

    def detected(self):
        with self.lock:
            return list(self.pylons)

    def report(self, state, message):
        self.status.publish(String(data=json.dumps(
            {"state": state, "active": self.active, "message": message},
            ensure_ascii=False,
        )))
        self.get_logger().info(f"{state}: {message}")

    def start_requested(self, _request, reply):
        with self.lock:
            if self.active:
                reply.message = "Миссия уже выполняется"
                return reply
            if not self.get_parameter("use_sim_time").value or time.monotonic() - self.last_clock > 3:
                reply.message = "Ожидается работающий Gazebo и use_sim_time:=true"
                return reply
            self.interrupt.clear()
            self.kill.clear()
            self.active = True
            self.report("preflight", "Проверка локализации и камеры")
            self.worker = threading.Thread(target=self.run, name="lep-survey", daemon=True)
            self.worker.start()
        reply.success = True
        reply.message = "Миссия запущена"
        return reply

    def stop_requested(self, _request, reply):
        return self.request_interrupt(reply, emergency=False)

    def kill_requested(self, _request, reply):
        return self.request_interrupt(reply, emergency=True)

    def request_interrupt(self, reply, emergency):
        with self.lock:
            if not self.active:
                reply.message = "Нет активной миссии"
                return reply
            if emergency:
                self.kill.set()
            self.interrupt.set()
        reply.success = True
        reply.message = "Команда принята"
        return reply

    def check_interrupt(self):
        if self.interrupt.is_set():
            raise Interrupted()

    def pause(self, seconds):
        if self.interrupt.wait(seconds):
            raise Interrupted()

    def position(self):
        return self.drone.get_position(FRAME)

    def preflight(self):
        deadline = time.monotonic() + 15
        problem = "Нет связи с PX4 через MAVROS"
        while time.monotonic() < deadline:
            self.check_interrupt()
            connected, updated = self.fcu_connection
            if not connected or time.monotonic() - updated > 5:
                problem = "Нет свежего подтверждения связи с PX4 через MAVROS"
                self.pause(0.25)
                continue
            problem = f"Нет координат в {FRAME}"
            try:
                position = self.position()
                if all(math.isfinite(value) for value in (position.x, position.y, position.z, position.yaw)):
                    break
            except TransformException:
                pass
            self.pause(0.25)
        else:
            raise RuntimeError(problem)
        if self.drone.is_armed():
            raise RuntimeError("Начните миссию после посадки предыдущего вылета")
        if not self.reset.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Узел распознавания не запущен")
        future = self.reset.call_async(Trigger.Request())
        deadline = time.monotonic() + 5.0
        while not future.done():
            self.pause(0.1)
            if time.monotonic() >= deadline:
                self.reset.remove_pending_request(future)
                raise TimeoutError("Распознавание не подтвердило начало миссии")
        if not future.result().success:
            raise RuntimeError(future.result().message)
        connected, updated = self.fcu_connection
        if not connected or time.monotonic() - updated > 5:
            raise RuntimeError("Связь с PX4 потеряна до взлёта")
        return position

    def fly(self, point, yaw, *, speed=SPEED):
        self.check_interrupt()
        if max(map(abs, point)) > 14.5:
            raise RuntimeError("Точка маршрута находится вне зоны карты")
        yaw = math.remainder(yaw, math.tau)
        self.goal = self.drone.navigate(
            frame_id=FRAME, x=point[0], y=point[1], z=SURVEY_HEIGHT,
            speed=speed, yaw=yaw,
        )
        deadline = time.monotonic() + 50.0
        arrived = False
        while time.monotonic() < deadline:
            self.check_interrupt()
            if not arrived:
                try:
                    arrived = bool(self.goal.wait(timeout=0.15))
                except (NavigationTimeoutError, TimeoutError):
                    pass
            try:
                position = self.position()
            except TransformException:
                self.pause(0.15)
                continue
            pos_error = math.dist(
                (position.x, position.y, position.z), (*point, SURVEY_HEIGHT)
            )
            heading_error = abs(math.remainder(position.yaw - yaw, math.tau))
            if arrived and pos_error <= 0.23 and heading_error <= 0.21:
                self.goal = None
                self.pause(0.2)
                return
            self.pause(0.1)
        raise TimeoutError("Дрон не достиг контрольной точки")

    def scan_start(self, home, yaw):
        self.report("searching", "Поиск опор по синим табличкам")
        for index in range(8):
            self.fly(home, yaw + index * math.tau / 8)
            self.pause(DWELL)
            if self.detected():
                return
        # Дополнительный поиск в свободной зоне взлёта.
        for index in range(16):
            outward = yaw + index * math.tau / 16
            point = offset(home, direction(outward), 2.3)
            for step in (0, -1, 1, -2, 2, 3):
                heading_offset = step * math.pi / 3
                self.fly(point, outward + heading_offset)
                self.pause(DWELL)
                if self.detected():
                    return
        raise RuntimeError("В зоне поиска не обнаружены таблички опор")

    def find_line(self, home):
        origin, axis, side = line_geometry(self.detected(), home)
        lane = offset(origin, side, DISCOVERY_LANE)
        if len(self.detected()) < 3:
            # Идём сбоку от линии и направляем камеру на синие таблички.
            for coordinate in (-6.5, -4.5, -2.5, -0.5, 1.5, 3.5, 5.5, 7.5, 9.5, 11.0):
                point = offset(lane, axis, coordinate)
                target = offset(origin, axis, coordinate - 2.2)
                self.fly(point, bearing(point, target))
                self.pause(DWELL)
                if len(self.detected()) >= 3:
                    break
        detected = self.detected()
        origin, axis, side = line_geometry(detected, home)
        ordered = sorted(
            detected,
            key=lambda pylon: projection((pylon["x"], pylon["y"]), origin, axis),
        )
        return ordered, axis, side

    def survey(self, pylons, axis, side):
        for index, pylon in enumerate(pylons, start=1):
            name = pylon["pylon_id"]
            center = (pylon["x"], pylon["y"])
            self.report("surveying", f"Обследование опоры {index}/{len(pylons)} ({name})")
            for forward, sidestep in ((2.2, SIDELANE), (2.9, SIDELANE), (1.7, 1.55)):
                point = offset(offset(center, axis, forward), side, sidestep)
                self.fly(point, bearing(point, center), speed=0.45)
                for _ in range(8):
                    self.pause(0.25)
                    if any(
                        found["pylon_id"] == name
                        and set(found.get("observed", ())) >= {1, 2, 3, 4}
                        for found in self.detected()
                    ):
                        break
                else:
                    continue
                break

    def cancel_goal(self):
        if self.goal is not None:
            try:
                self.goal.cancel()
            except Exception as error:
                self.get_logger().warning(f"Отмена цели: {error}")
            self.goal = None

    def disarm(self):
        if not self.kill_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("В Gazebo недоступен MAVROS CommandLong")
        # PX4 может отклонить обычный дизарм в воздухе.
        request = CommandLong.Request(
            command=MAV_CMD_COMPONENT_ARM_DISARM, param1=0.0, param2=MAVLINK_FORCE_DISARM
        )
        future = self.kill_client.call_async(request)
        deadline = time.monotonic() + 4
        while not future.done():
            if time.monotonic() >= deadline:
                self.kill_client.remove_pending_request(future)
                raise TimeoutError("PX4 SITL не подтвердил команду дизарма")
            time.sleep(0.1)
        if not future.result().success:
            raise RuntimeError(f"PX4 SITL отклонил дизарм, код {future.result().result}")
        deadline = time.monotonic() + 5
        while self.drone.is_armed() and time.monotonic() < deadline:
            time.sleep(0.15)
        if self.drone.is_armed():
            raise RuntimeError("Не получено подтверждение дизарма")

    def land(self):
        if not self.landing_requested:
            self.landing_requested = True
            if not self.drone.land():
                raise RuntimeError("Контроллер не подтвердил команду посадки")
        deadline = time.monotonic() + 45
        while self.drone.is_armed() and time.monotonic() < deadline:
            if self.kill.is_set():
                return
            time.sleep(0.15)
        if self.drone.is_armed() and not self.kill.is_set():
            raise TimeoutError("Посадка не подтверждена")

    def run(self):
        outcome = ("failed", "Миссия прервана")
        self.landing_requested = False
        launched = False
        try:
            position = self.preflight()
            home = (position.x, position.y)
            self.report("takeoff", "Взлёт")
            self.check_interrupt()
            launched = True
            self.fly(home, position.yaw)
            self.scan_start(home, position.yaw)
            pylons, axis, side = self.find_line(home)
            self.survey(pylons, axis, side)
            self.report("returning", "Возврат к точке старта")
            self.fly(home, position.yaw)
            self.check_interrupt()
            self.report("landing", "Посадка в точке старта")
            self.land()
            self.check_interrupt()
            rows = self.detected()
            count = sum(len(pylon.get("observed", ())) for pylon in rows)
            state = "complete" if len(rows) == 3 and count == 12 else "incomplete"
            outcome = (state, f"Дрон вернулся к старту. Опоры: {len(rows)}/3, изоляторы: {count}/12")
        except Interrupted:
            outcome = ("stopped", "Миссия прервана оператором")
        except Exception as error:
            outcome = ("failed", str(error))
        finally:
            self.cancel_goal()
            try:
                if launched and self.kill.is_set():
                    self.report("disarming", "Аварийный дизарм")
                    self.disarm()
                    outcome = ("killed", "Моторы отключены")
                elif launched and self.drone.is_armed():
                    self.report("landing", "Посадка после прерывания")
                    self.land()
                    if self.kill.is_set():
                        self.report("disarming", "Аварийный дизарм")
                        self.disarm()
                        outcome = ("killed", "Моторы отключены")
            except Exception as error:
                outcome = ("failed", str(error))
            with self.lock:
                self.active = False
                self.report(*outcome)


def main():
    # Отдельный контекст ROS изолирует исполнитель миссии от потока Clover2.
    drone = Clover2("lep_flight_control")
    context = Context()
    rclpy.init(context=context)
    node = FlightMission(drone, context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        node.interrupt.set()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown(context=context)


if __name__ == "__main__":
    main()
