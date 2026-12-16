from __future__ import annotations

import ast
import subprocess
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
PIN = "34300099fadfc772965962dec837bf436706188f"
STABLE_DEVICE = (
    "/dev/serial/by-id/"
    "usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
    "3c21860b3b70f01184b98a301045c30f-if00-port0"
)


def test_lidar_dependency_is_source_pinned() -> None:
    manifest = yaml.safe_load((ROOT / "ros2_ws/lidar.repos").read_text())
    driver = manifest["repositories"]["sllidar_ros2"]

    assert driver == {
        "type": "git",
        "url": "https://github.com/Slamtec/sllidar_ros2.git",
        "version": PIN,
    }
    importer = (ROOT / "scripts/import_lidar_dependencies.sh").read_text()
    assert f'PIN="{PIN}"' in importer
    assert "refusing to overwrite" in importer
    assert "sllidar_ros2-clean-shutdown.patch" in importer
    assert "PATCHED_SOURCE_SHA256=" in importer

    patch_path = ROOT / "ros2_ws/patches/sllidar_ros2-clean-shutdown.patch"
    shutdown_patch = patch_path.read_text()
    assert "delete drv;" in shutdown_patch
    assert "drv = nullptr;" in shutdown_patch
    assert "delete _channel;" in shutdown_patch
    assert "_channel = nullptr;" in shutdown_patch
    subprocess.run(
        ["git", "apply", "--numstat", str(patch_path)],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    )


def test_hardware_lidar_config_is_canonical_and_uses_system_time() -> None:
    config = yaml.safe_load(
        (
            ROOT
            / "ros2_ws/src/tennis_robot/config/hardware_lidar.yaml"
        ).read_text()
    )["sllidar_node"]["ros__parameters"]

    assert config["use_sim_time"] is False
    assert config["channel_type"] == "serial"
    assert config["serial_port"] == STABLE_DEVICE
    assert config["serial_baudrate"] == 460800
    assert config["frame_id"] == "lidar_link"
    assert config["scan_mode"] == "Standard"


def test_minimal_hardware_launch_has_scan_snapshot_and_bench_tf_contract() -> None:
    launch_path = (
        ROOT
        / "ros2_ws/src/tennis_robot/launch/lidar_hardware.launch.py"
    )
    source = launch_path.read_text()
    ast.parse(source)

    assert 'remappings=[("scan", "/scan")]' in source
    assert '"use_sim_time": False' in source
    assert 'sigterm_timeout="10"' in source
    assert '"--frame-id", "base_link"' in source
    assert '"--child-frame-id", "lidar_link"' in source
    assert '"publish_temporary_bench_tf"' in source
    assert 'executable="sensor_snapshot_node"' in source
    assert 'DeclareLaunchArgument(\n                "start_sensor_snapshot"' in source


def test_combined_real_sensor_launch_reuses_stable_lidar_config() -> None:
    source = (
        ROOT / "ros2_ws/src/tennis_robot/launch/real_sensors.launch.py"
    ).read_text()
    ast.parse(source)

    assert STABLE_DEVICE in source.replace('"\n    "', "")
    assert '"/config/hardware_lidar.yaml"' in source
    assert '"use_sim_time": False' in source
    assert "/dev/ttyUSB0" not in source
    assert '"/config/hardware_oak_d_lite.yaml"' in source
    assert 'executable="physical_sensor_adapter_node"' in source
    assert 'SetEnvironmentVariable("SENSOR_SNAPSHOT_SOURCE", "physical")' in source
    assert 'SetEnvironmentVariable("ROBOT_SENSOR_FILE", sensor_file)' in source
    assert 'condition=IfCondition(LaunchConfiguration("start_sensor_snapshot"))' in source


def test_oak_hardware_profile_matches_sensor_contract() -> None:
    config = yaml.safe_load(
        (ROOT / "ros2_ws/src/tennis_robot/config/hardware_oak_d_lite.yaml").read_text()
    )["oak"]["ros__parameters"]

    assert config["use_sim_time"] is False
    assert config["camera"]["i_pipeline_type"] == "RGBD"
    assert config["camera"]["i_nn_type"] == "none"
    assert config["camera"]["i_usb_speed"] == "SUPER"
    assert config["rgb"]["i_output_isp"] is False
    assert config["rgb"]["i_color_order"] == "RGB"
    assert (config["rgb"]["i_width"], config["rgb"]["i_height"]) == (640, 480)
    assert config["rgb"]["i_fps"] == 31.25
    assert (config["stereo"]["i_width"], config["stereo"]["i_height"]) == (640, 480)
    assert config["left"]["i_fps"] == config["right"]["i_fps"] == 31.25
    assert config["stereo"]["i_align_depth"] is True
