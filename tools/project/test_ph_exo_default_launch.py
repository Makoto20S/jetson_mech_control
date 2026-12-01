"""Exercise the two installed fixed-pose launches with their default ROS configuration."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import time


ROOT = Path(__file__).resolve().parents[2]
STATE_TOPIC = "/ph_exo/state"
SERVICE_ROOT = "/exoskeleton/impedance/"


def stop_launch(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / ".local/validation"):
        parser.error("--output must be under the project's .local/validation directory")
    if (os.environ.get("EXO_SYNC_LOCK_HELD") != "1"
            or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
            or os.environ.get("ROS_DOMAIN_ID") != "184"):
        parser.error("hold the project lock and set ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=184")
    output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(output / "ros_logs")

    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from controller_manager_msgs.srv import ListControllers
    from mech_exo_state.msg import RobotState
    from rclpy.qos import qos_profile_sensor_data
    from std_srvs.srv import Trigger
    import yaml

    config = Path(get_package_share_directory("mech_assist_control")) / "config/ph_exo_upper.yaml"
    default = yaml.safe_load(config.read_text(encoding="utf-8"))["exoskeleton_control"]["ros__parameters"]
    assert default["hold.backend"] == "simulation" and not default["allow_motor_output"], default

    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node("ph_exo_default_launch_test")
        cleanup.callback(node.destroy_node)
        processes = []

        def launch(package, filename, *arguments):
            log = cleanup.enter_context((output / f"{package}.log").open("w", encoding="utf-8"))
            process = subprocess.Popen(
                ["ros2", "launch", package, filename, *arguments],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            cleanup.callback(stop_launch, process)
            processes.append(process)

        def wait_for(predicate, timeout, reason):
            deadline = time.monotonic() + timeout
            while not predicate():
                if any(child.poll() is not None for child in processes):
                    raise AssertionError(f"Launch exited before {reason}; see {output}")
                if time.monotonic() >= deadline:
                    raise AssertionError(f"Timed out waiting for {reason}; see {output}")
                rclpy.spin_once(node, timeout_sec=0.05)

        def call(client, request):
            future = client.call_async(request)
            wait_for(future.done, 5, client.srv_name)
            return future.result()

        latest_state = None

        def on_state(message):
            nonlocal latest_state
            latest_state = message

        node.create_subscription(RobotState, STATE_TOPIC, on_state, qos_profile_sensor_data)
        controllers = node.create_client(ListControllers, default["hold.cm"] + "/list_controllers")
        clients = {name: node.create_client(Trigger, SERVICE_ROOT + name)
                   for name in ("start", "status", "stop")}
        launch("mech_bringup", "ph_exo_fixed_pose.launch.py",
               f"output:={output / 'manager'}", "state:=true")
        launch("mech_assist_control", "ph_exo_upper.launch.py")

        wait_for(lambda: all(client.service_is_ready() for client in (*clients.values(), controllers)),
                 25, "upper and controller-manager services")
        wait_for(lambda: latest_state is not None and latest_state.q_valid
                 and latest_state.q_velocity_valid and latest_state.mapping_confirmed,
                 20, f"valid RobotState on {STATE_TOPIC}")
        assert default["hold.state"] == STATE_TOPIC, default["hold.state"]

        def controller_waiting():
            response = call(controllers, ListControllers.Request())
            return any(c.name == "ref01_impedance" and c.state == "inactive"
                       for c in response.controller)

        wait_for(controller_waiting, 15, "inactive fixed pose controller")

        def status():
            response = call(clients["status"], Trigger.Request())
            assert response.success, response.message
            return json.loads(response.message)

        result = call(clients["start"], Trigger.Request())
        assert result.success, result.message
        latest = {}

        def has_phase(phases):
            nonlocal latest
            latest = status()
            return latest["state"] in phases

        wait_for(lambda: has_phase({"running", "stopped", "unconfirmed"}), 10, "fixed pose running")
        assert latest["state"] == "running" and latest["backend"] == "simulation", latest
        result = call(clients["stop"], Trigger.Request())
        assert result.success, result.message
        wait_for(lambda: has_phase({"stopped", "unconfirmed"}), 8, "confirmed simulation stop")
        assert latest["state"] == "stopped" and latest["stop_ok"], latest
        print(f"Installed defaults: received {STATE_TOPIC}, reached running, stopped successfully")


if __name__ == "__main__":
    main()
