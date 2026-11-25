"""Run the 1112 wire protocol over private IPC endpoints; never connects to CARLA."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import zmq


EGO = "gaasd.carla.ego_state.v1"
REQUEST = "gaasd.carla.apa_plan_request.v1"
CONTROL = "gaasd.carla.control_cmd.v1"
PLAN = "gaasd.carla.apa_plan_result.v1"
VERSION = "0.13.0"


def send(pub, topic, payload):
    message = {
        "header": {
            "protocol": "gaasd_carla_bridge",
            "protocol_version": VERSION,
            "message_type": topic,
            "coordinate_frame": "carla_world",
            "frame_id": payload["frame_id"],
            "sim_time_sec": payload["sim_time_sec"],
            "delta_time_sec": 0.02,
        },
        "payload": payload,
    }
    pub.send_multipart([topic.encode(), json.dumps(message).encode()])


def receive(sub, frame=None, timeout=2.0):
    received = {}
    until = time.monotonic() + timeout
    while len(received) != 2 and time.monotonic() < until:
        if sub.poll(max(1, int(1000 * (until - time.monotonic())))):
            channel, wire = sub.recv_multipart()
            topic = channel.decode()
            wire = json.loads(wire)
            assert wire["header"]["protocol_version"] == VERSION, wire
            assert wire["header"]["message_type"] == topic, wire
            payload = wire["payload"]
            if frame is None or payload["carla_frame_id"] == frame:
                received[topic] = payload
    assert set(received) == {CONTROL, PLAN}, (frame, received)
    assert received[CONTROL]["carla_frame_id"] == received[PLAN]["carla_frame_id"]
    return received[CONTROL], received[PLAN]


def next_frame(current, obstacles=()):
    current.update(
        carla_frame_id=current["carla_frame_id"] + 1,
        frame_id=current["frame_id"] + 1,
        sim_time_sec=round(current["sim_time_sec"] + 0.02, 10),
    )
    current["scene"] = {"version": current["carla_frame_id"], "obstacles": list(obstacles)}


def check_stop(control):
    assert control["StopReq"] is True, control
    assert control["actuator"]["throttle"] == 0.0, control
    assert control["actuator"]["brake"] == 1.0, control


def check_bridge_receiver(control, profile_file, bridge_dir):
    if bridge_dir is None:
        return
    sys.path.insert(0, bridge_dir)
    import carla_bridge_apa as original
    receiver = object.__new__(original.ApaCarlaBridge)
    receiver.cfg = original.default_config(profile_file)
    receiver.vehicle_profile_id = receiver.cfg["apa"]["vehicle_profile_id"]
    receiver.safety_stop = original.SafetyStop(receiver.cfg["safety"])
    receiver._recovery_config = receiver.cfg["safety"]
    receiver.recovery_stop = original.SafetyStop(receiver._recovery_config)
    receiver.parking_enabled = True
    receiver.parking_action = 1
    receiver.planning_only = False
    receiver._sync_task_key = (True, 1)
    receiver._sync_fault = ""
    receiver._control_ack = False
    receiver._pending_control = {
        k: control[k] for k in ("session_id", "task_id", "carla_frame_id", "sim_time_sec")
    }
    receiver.session_id = control["session_id"]
    receiver.task_id = control["task_id"]
    if control["replan"]["state"] == "ready":
        receiver._recovery_id = control["replan"]["recovery_id"]
        receiver._path_version = control["replan"]["path_version"]
    else:
        receiver._recovery_id = receiver._path_version = 0
    applied = []
    receiver.apply_control = applied.append

    def fail(reason):
        raise AssertionError("Unmodified Bridge rejected command: " + reason)

    receiver.fail_sync = fail
    receiver.accept_control(control)
    assert receiver._control_ack and applied == [control]


def exercise(pub, sub, profile, profile_file, bridge_dir):
    stopped = {"event_id": 0, "state": "none", "reason": "", "standstill_sec": 0.0}
    common = {
        "session_id": "apa-wire-test", "task_id": 1, "frame_id": 10,
        "carla_frame_id": 10, "sim_time_sec": 1.0, "vehicle_profile_id": profile,
        "vehicle_reference_point": "rear_axle_center", "vehicle_x": 0.0,
        "vehicle_y": 0.0, "vehicle_yaw": 0.0, "parking_action": 1,
    }
    ego = dict(common, cycle_time=0.02, vehicle_speed=0.0, vehicle_acceleration=0.0,
               vehicle_motion_speed=0.0, road_gravity_x=0.0, road_gravity_y=0.0,
               vehicle_steering_command_rad=0.0, gear_pos=1, parking_enabled=True,
               scene={"version": 10, "obstacles": []}, safety_state=stopped.copy(),
               recovery={"recovery_id": 0, "stop": stopped.copy()})
    req = dict(common, target_slot_kind=1, target_x=5.0, target_y=0.0, target_theta=0.0,
               r_min=5.5, entry_point_x=3.0, entry_point_y=0.0,
               slot_point1_x=3.0, slot_point1_y=-2.0, slot_point2_x=3.0, slot_point2_y=2.0,
               slot_point3_x=10.0, slot_point3_y=2.0, slot_point4_x=10.0, slot_point4_y=-2.0,
               slot_entry=1, parking_type=2, surrounding_type=3, angle_offset=0.0,
               shortcut_switch=False, shortcut_threshold=0.0, need_hybrid_algorithm_fusion=True)
    for group, fields in {
        "boundary_line": ("x1", "y1", "x2", "y2"),
        "virtual_boundary_line": (),
        "slot_track_stopper": ("x1", "y1", "x2", "y2"),
        "boundary_sep_point": ("x", "y"),
        "stopper_point": ("x", "y"),
    }.items():
        req[group + "_num"] = 0
        req.update({group + "_" + field: [] for field in fields})
    req.update({k: [] for k in ("virtual_boundary_p1_x", "virtual_boundary_p1_y",
                                "virtual_boundary_p2_x", "virtual_boundary_p2_y")})
    send(pub, EGO, ego)
    send(pub, REQUEST, req)
    control, _ = receive(sub, 10)
    until = time.monotonic() + 2.0
    while not control["input_validation"]["request_valid"] and time.monotonic() < until:
        control, _ = receive(sub, 10)
    assert control["replan"]["state"] == "stopping", control
    check_stop(control)
    assert control["session_id"] == "apa-wire-test" and control["task_id"] == 1
    check_bridge_receiver(control, profile_file, bridge_dir)

    ego["recovery"] = {
        "recovery_id": control["replan"]["recovery_id"],
        "stop": {"event_id": 1, "state": "stopped", "reason": "initial_plan", "standstill_sec": 0.8},
    }
    for _ in range(240):
        next_frame(ego)
        send(pub, EGO, ego)
        control, plan = receive(sub, ego["carla_frame_id"])
        assert not control["input_validation"]["error"], control
        if control["actuator"]["throttle"] > 0:
            assert control["replan"]["path_version"] >= 1
            assert control["control_step_count"] > 0
            assert plan["success"] is True
            assert len(plan["path_point_x"]) == len(plan["path_point_odo"]) > 1
            assert abs(plan["path_point_x"][-1] - 5.0) < 0.1
            break
        time.sleep(0.01)
    else:
        raise AssertionError("Native planner did not reach tracking")
    send(pub, EGO, ego)
    replay, _ = receive(sub, ego["carla_frame_id"])
    assert replay["control_step_count"] == control["control_step_count"], replay
    assert replay["actuator"] == control["actuator"], replay
    check_bridge_receiver(control, profile_file, bridge_dir)

    crossing = {"id": "actor:crossing", "velocity_x": 0.0, "velocity_y": 0.0,
                "footprint": [{"x": x, "y": y} for x, y in (
                    (2.8, 2.4), (3.2, 2.4), (3.2, 2.8), (2.8, 2.8))]}
    next_frame(ego, [crossing])
    send(pub, EGO, ego)
    stationary, _ = receive(sub, ego["carla_frame_id"])
    assert stationary["online_safety"]["blocked"] is False, stationary
    assert stationary["actuator"]["throttle"] > 0.0, stationary
    next_frame(ego, [dict(crossing, velocity_y=-2.0)])
    send(pub, EGO, ego)
    blocked, _ = receive(sub, ego["carla_frame_id"])
    assert blocked["online_safety"]["blocked"], blocked
    assert blocked["online_safety"]["obstacle_id"] == crossing["id"], blocked
    check_stop(blocked)
    check_bridge_receiver(blocked, profile_file, bridge_dir)

    # Same frame, different feedback: original contract invalidates the identity.
    send(pub, EGO, dict(ego, vehicle_speed=0.01))
    bad, _ = receive(sub, ego["carla_frame_id"])
    assert bad["input_validation"]["error"], bad
    check_stop(bad)
    next_frame(ego)
    send(pub, EGO, ego)
    good_again, _ = receive(sub, ego["carla_frame_id"])
    assert good_again["input_validation"]["error"], good_again
    check_stop(good_again)


def main():
    runner, config, profile_header = map(Path, sys.argv[1:4])
    bridge_dir = sys.argv[4] if len(sys.argv) > 4 else None
    profile = next(line.split('"')[1] for line in profile_header.read_text().splitlines()
                   if line.startswith("#define APA_VEHICLE_PROFILE_ID "))
    with tempfile.TemporaryDirectory(prefix="apa-wire-") as directory, zmq.Context() as ctx:
        endpoint = "ipc://" + directory
        pub = ctx.socket(zmq.PUB)
        sub = ctx.socket(zmq.SUB)
        pub.linger = sub.linger = 0
        pub.bind(endpoint + "/ego")
        sub.setsockopt(zmq.SUBSCRIBE, CONTROL.encode())
        sub.setsockopt(zmq.SUBSCRIBE, PLAN.encode())
        sub.connect(endpoint + "/commands")
        env = dict(os.environ, GAASD_CARLA_INPUT_ENDPOINT=endpoint + "/ego",
                   GAASD_CARLA_OUTPUT_ENDPOINT=endpoint + "/commands")
        with tempfile.TemporaryFile() as log:
            process = subprocess.Popen([runner, config], env=env, stdout=log, stderr=log)
            try:
                time.sleep(0.25)
                assert process.poll() is None, process.returncode
                exercise(pub, sub, profile, config.with_name("apa_vehicle_profile.json"), bridge_dir)
            except BaseException:
                log.seek(0)
                sys.stderr.buffer.write(log.read()[-12000:])
                raise
            finally:
                pub.close()
                sub.close()
                if process.poll() is None:
                    process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            assert process.returncode == 0, process.returncode
    print("1112 protocol: native planning, replay, crossing prediction and latched safe stop passed")


if __name__ == "__main__":
    main()
