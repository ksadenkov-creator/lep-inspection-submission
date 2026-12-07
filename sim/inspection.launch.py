"""Запуск мира обследования с Clover2 и ROS 2."""

import os
import re
import shlex
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


WORLD = "clover2_aruco"
MODEL = "px4"
LEGACY_FRONT_XYZ = "0.24 0 -0.02"


def share(package, *parts):
    return Path(get_package_share_directory(package)).joinpath(*parts)


def include(path, **arguments):
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(path)),
        launch_arguments=arguments.items(),
    )


def camera_bridge(camera_name, link, sensor):
    optical_frame = f"{camera_name}_link"
    gz_sensor = f"/world/{WORLD}/model/{MODEL}/link/{link}/sensor/{sensor}"
    params = {"use_sim_time": True, "bridge_names": ["image", "info"],
              "override_frame_id": optical_frame}
    for key, ros_suffix, gz_suffix, ros_type, gz_type in (
        ("image", "image_raw", "image", "Image", "Image"),
        ("info", "camera_info", "camera_info", "CameraInfo", "CameraInfo"),
    ):
        prefix = f"bridges.{key}."
        params.update({
            prefix + "ros_topic_name": f"/{camera_name}/{ros_suffix}",
            prefix + "gz_topic_name": f"{gz_sensor}/{gz_suffix}",
            prefix + "ros_type_name": f"sensor_msgs/msg/{ros_type}",
            prefix + "gz_type_name": f"gz.msgs.{gz_type}",
            prefix + "direction": "GZ_TO_ROS",
            prefix + "frame_id": optical_frame,
            prefix + "lazy": True,
        })
    return Node(package="ros_gz_bridge", executable="parameter_bridge",
                name=f"inspection_{camera_name}_bridge", parameters=[params])


def static_tf(name, parent, child, xyz="0 0 0", roll="0", yaw="0"):
    x, y, z = xyz.split()
    return Node(
        package="tf2_ros", executable="static_transform_publisher", name=name,
        arguments=["--x", x, "--y", y, "--z", z, "--roll", roll, "--yaw", yaw,
                   "--frame-id", parent, "--child-frame-id", child],
    )


def prepare_legacy_model(gz_share, data_dir):
    tree = ET.parse(gz_share / "models/x500_mono_cam_down/model.sdf")
    model = tree.getroot().find("model")
    for uri in model.findall("include/uri"):
        if uri.text == "x500":
            uri.text = "model://x500"
    robot_config = share("clover2_description", "config", "robots", "klever5.yaml")
    if robot_config.is_file():
        import yaml

        modules = yaml.safe_load(robot_config.read_text(encoding="utf-8"))["modules"]
        main_mount = modules["main_camera"]
        for component in model.findall("include"):
            if component.findtext("uri") == "model://mono_cam":
                component.find("pose").text = f"{main_mount['xyz']} {main_mount['rpy']}"
    link = ET.fromstring(f"""
<link name="inspection_front_mount">
  <pose relative_to="base_link">{LEGACY_FRONT_XYZ} 0 0 0</pose>
  <inertial><mass>0.005</mass><inertia>
    <ixx>0.000001</ixx><iyy>0.000001</iyy><izz>0.000001</izz>
  </inertia></inertial>
  <visual name="camera_housing">
    <geometry><box><size>0.025 0.045 0.03</size></box></geometry>
  </visual>
  <sensor name="front_camera" type="camera">
    <always_on>true</always_on><update_rate>24</update_rate>
    <camera>
      <horizontal_fov>1.5</horizontal_fov>
      <image><width>640</width><height>480</height><format>R8G8B8</format></image>
      <clip><near>0.04</near><far>60</far></clip>
    </camera>
  </sensor>
</link>
""")
    model.append(link)
    model.append(ET.fromstring(
        '<joint name="inspection_front_joint" type="fixed">'
        '<parent>base_link</parent><child>inspection_front_mount</child></joint>'
    ))
    destination = data_dir / "inspection_x500.sdf"
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return destination


def legacy_vehicle(gz_share, data_dir):
    from px4_sim.actions import PX4Sitl

    vehicle = Node(
        package="ros_gz_sim", executable="create", output="screen",
        parameters=[{"world": WORLD, "file": str(prepare_legacy_model(gz_share, data_dir)),
                     "name": MODEL, "allow_renaming": False, "z": 0.5}],
    )
    sitl = PX4Sitl(
        name=MODEL, workdir="/tmp/clover2_px4_workdir",
        extra_envs={"PX4_GZ_STANDALONE": "1", "PX4_GZ_MODEL_NAME": MODEL},
    )

    def start_px4(event, _context):
        if event.returncode:
            raise RuntimeError(f"Не удалось создать дрон в Gazebo ({event.returncode})")
        return [sitl]

    return [
        RegisterEventHandler(OnProcessExit(target_action=vehicle, on_exit=start_px4)),
        vehicle,
        static_tf("inspection_front_optical_frame", "base_link", "front_camera_link",
                  xyz=LEGACY_FRONT_XYZ, roll="-1.57079632679", yaw="-1.57079632679"),
    ]


def configure_bringup(data_dir, modern):
    source = share("clover2_bringup", "launch", "klever5.launch.xml")
    tree = ET.parse(source)
    root = tree.getroot()
    bridge_include = next((node for node in root.findall("include")
                           if node.get("file", "").endswith("/fcu_bridge.launch.xml")), None)
    if bridge_include is not None:
        # Маршрут передаётся через Clover2, поэтому загрузка миссий и параметров PX4 не нужна.
        config = share("clover2_bringup", "params", "mavros_default.yaml")
        params = yaml.safe_load(config.read_text(encoding="utf-8"))
        common = params.setdefault("/**", {}).setdefault("ros__parameters", {})
        common["plugin_denylist"] = list(dict.fromkeys(
            [*common.get("plugin_denylist", []), "mission", "param"]
        ))
        config_path = data_dir / "inspection_mavros.yaml"
        config_path.write_text(yaml.safe_dump(params), encoding="utf-8")
        bridge_tree = ET.parse(source.parent / "snippets" / "fcu_bridge.launch.xml")
        bridge_tree.getroot().find("fcu_bridge").set("mavros_params_file", str(config_path))
        bridge_path = data_dir / "inspection_fcu_bridge.launch.xml"
        bridge_tree.write(bridge_path, encoding="utf-8", xml_declaration=True)
        bridge_include.set("file", str(bridge_path))

    for pipeline in root.findall("include"):
        if modern or not pipeline.get("file", "").endswith("camera_pipeline.launch.xml"):
            continue
        is_main = any(a.get("name") == "camera_name" and a.get("value") == "main_camera"
                      for a in pipeline.findall("arg"))
        if not is_main:
            continue
        for arg in pipeline.findall("arg"):
            if arg.get("name") == "camera_link":
                arg.set("value", "camera_link")
            elif arg.get("name") == "camera_sensor":
                arg.set("value", "imager")
    destination = data_dir / "inspection_bringup.launch.xml"
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return destination


def prepare_modern_spawn(spawn_file, data_dir):
    source = spawn_file.read_text(encoding="utf-8")
    source = re.sub(r'("z"\s*:\s*)0\.5\b', r'\g<1>0.11', source)
    config = share("clover2_description", "config", "robots", "klever5.yaml")
    config_arg = '" description_share:=",'
    if config.is_file() and config_arg in source:
        robot = yaml.safe_load(config.read_text(encoding="utf-8"))
        camera = robot.get("simulation", {}).get("camera", {})
        if "update_rate" in camera:
            # Снижаем нагрузку рендера, сохраняя разрешение и калибровку камер.
            camera["update_rate"] = min(camera["update_rate"], 12)
            path = data_dir / "inspection_robot.yaml"
            path.write_text(yaml.safe_dump(robot), encoding="utf-8")
            setting = " config_file:=" + shlex.quote(str(path))
            source = source.replace(config_arg, f"{setting!r},\n                {config_arg}", 1)
    destination = data_dir / "inspection_spawn.launch.py"
    destination.write_text(source, encoding="utf-8")
    return destination


def setup(context):
    data_dir = Path(LaunchConfiguration("data_dir").perform(context)).resolve()
    render_engine = LaunchConfiguration("render_engine").perform(context)
    gui = LaunchConfiguration("gui").perform(context) == "true"
    gz_share = share("clover2_gz_sim")
    params_file = data_dir / "inspection_params.yaml"
    stock_params = share("clover2_sim", "params", "klever5.yaml")
    params = yaml.safe_load(stock_params.read_text(encoding="utf-8"))
    tracker = params.setdefault("/**/aruco_tracker", {}).setdefault("ros__parameters", {})
    # У площадки один маркер, поэтому используем его позу из детектора.
    tracker["solver"] = "average"
    params_file.write_text(yaml.safe_dump(params), encoding="utf-8")
    spawn_file = gz_share / "launch/spawn.launch.py"
    modern = "enable_front_camera" in spawn_file.read_text(encoding="utf-8")
    args = [str(data_dir / "line_aruco.sdf"), "-r", "-v", "2",
            "--render-engine", render_engine]
    if not gui:
        args.append("-s")
        if render_engine == "ogre2":
            args.append("--headless-rendering")
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.pathsep.join(filter(None, [
            str(gz_share / "models"), os.environ.get("GZ_SIM_RESOURCE_PATH"),
        ]))),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", os.pathsep.join(filter(None, [
            str(gz_share / "lib"), os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH"),
        ]))),
        include(share("ros_gz_sim", "launch", "gz_sim.launch.py"),
                gz_args=shlex.join(args), on_exit_shutdown="true"),
        include(gz_share / "launch/bridge.launch.py"),
        static_tf("inspection_aruco_map_alias", "map", "aruco_map"),
        static_tf("inspection_front_optical_alias", "front_camera_link", "front_camera_optical"),
    ]
    if modern:
        # Убираем падение с 0,5 м при инициализации смещения MAVROS.
        spawn_file = prepare_modern_spawn(spawn_file, data_dir)
        actions.append(include(spawn_file, use_sim_time="true", log_level="info",
                               params_file=str(params_file), world=WORLD, name=MODEL,
                               enable_main_camera="true", enable_front_camera="true",
                               enable_led_strip="false"))
        camera_mounts = [("base_link", "main_camera"), ("front_camera_body_link", "front_camera")]
    else:
        actions.extend(legacy_vehicle(gz_share, data_dir))
        camera_mounts = [("camera_link", "imager"), ("inspection_front_mount", "front_camera")]

    actions.append(include(configure_bringup(data_dir, modern), **{
        "use_sim_time": "true", "params_file": str(params_file),
        "fcu_bridge.fcu_conn": "udp", "main_camera.enable": "true",
        "front_camera.enable": "true" if modern else "false",
        "localization.map_server.enable": "true",
        "localization.aruco_tracker.enable": "true",
        "localization.map_server.map_filename": str(data_dir / "aruco_map.yaml"),
        "sensing_pkg": "clover2_gz_sim",
        "indication.led_strip": "false", "display.enable": "false",
    }))
    for camera_name, (link, sensor) in zip(("main_camera", "front_camera"), camera_mounts):
        actions.append(camera_bridge(camera_name, link, sensor))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("data_dir"),
        DeclareLaunchArgument("render_engine", default_value="ogre", choices=["ogre", "ogre2"]),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
