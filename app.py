from flask import Flask, render_template, jsonify, request
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64
from collections import deque
from mavros_msgs.msg import State, StatusText

from modules.arming import execute_arm
from modules.disarming import execute_disarm
from modules.killswitch import execute_killswitch
from modules.takeoff import execute_takeoff
from modules.land import execute_land
from modules.rtl import execute_rtl
from modules.ros_names import detect_prefix
from modules.sitl_offset import SitlOffset
from modules.mission import (DESTINATIONS, CHARGING_PORTS, plan_route,
                             execute_waypoints, execute_clear_mission, _enter_mode)
from modules.sequence import CheckpointSequence
from modules.ros_names import find_service
from mavros_msgs.srv import SetMode

app = Flask(__name__)

if not rclpy.ok():
    rclpy.init()
ros_node = Node("gcs_backend_node")
state_lock = threading.Lock()
command_lock = threading.Lock()
vehicle = {"state": None, "gps": None, "imu": None, "relative_altitude": None,
           "state_topic": None, "gps_topic": None, "alt_topic": None,
           "state_time": 0.0}
px4_msgs = deque(maxlen=40)   # (waktu monotonic, severity, teks) dari PX4
sitl = SitlOffset()
gcs_link = {"port": None, "peer": None, "packets": 0, "heartbeats_sent": 0,
            "bound": False, "error": None}


def _store(key, value, topic_key=None, topic=None):
    with state_lock:
        vehicle[key] = value
        if key == "state":
            vehicle["state_time"] = time.monotonic()
        if topic_key:
            vehicle[topic_key] = topic


def _on_gps(msg, topic):
    sitl.update(msg.latitude, msg.longitude)
    _store("gps", msg, "gps_topic", topic)


# Instalasi MAVROS berbeda namespace: /mavros/state (ros2 launch mavros px4.launch)
# atau /state (ros2 run mavros mavros_node). Kita berlangganan ke keduanya.
# qos_profile_sensor_data (BEST_EFFORT) kompatibel dengan publisher RELIABLE maupun BEST_EFFORT.
for prefix in ("/mavros", ""):
    ros_node.create_subscription(
        State, f"{prefix}/state",
        lambda msg, t=f"{prefix}/state": _store("state", msg, "state_topic", t),
        qos_profile_sensor_data)
    ros_node.create_subscription(
        NavSatFix, f"{prefix}/global_position/global",
        lambda msg, t=f"{prefix}/global_position/global": _on_gps(msg, t),
        qos_profile_sensor_data)
    ros_node.create_subscription(
        StatusText, f"{prefix}/statustext/recv",
        lambda msg: px4_msgs.append((time.monotonic(), int(msg.severity), str(msg.text))),
        qos_profile_sensor_data)
    ros_node.create_subscription(
        Imu, f"{prefix}/imu/data",
        lambda msg: _store("imu", msg),
        qos_profile_sensor_data)
    ros_node.create_subscription(
        Float64, f"{prefix}/global_position/rel_alt",
        lambda msg, t=f"{prefix}/global_position/rel_alt": _store("relative_altitude", float(msg.data), "alt_topic", t),
        qos_profile_sensor_data)


def _msgs_since(t0, min_severity=4):
    """Pesan PX4 (severity <= 4 = warning/error/critical) sejak waktu t0."""
    return [f"{t}" for (ts, sev, t) in list(px4_msgs) if ts >= t0 and sev <= min_severity]


def _snapshot():
    with state_lock:
        return dict(vehicle)


def _run_command(function, *args, wait=0.0, **kwargs):
    if not command_lock.acquire(timeout=wait):
        return False, "Perintah lain sedang diproses. Tunggu hingga selesai."
    try:
        return function(ros_node, *args, **kwargs)
    except Exception as exc:
        ros_node.get_logger().error(f"Command error: {exc}")
        return False, f"Terjadi kesalahan perintah: {exc}"
    finally:
        command_lock.release()


def _json_result(result):
    success, message = result
    return jsonify({"success": bool(success), "message": str(message)}), (200 if success else 400)


def _launch_leg(points, land_at_end, from_ground, cancelled):
    v = _snapshot()
    return _run_command(execute_waypoints, v["state"], v["gps"],
                        None if from_ground else v["relative_altitude"], points,
                        sequence_options["altitude"], wait=10.0, transform=sitl.to_sim,
                        state_getter=lambda: _snapshot()["state"], msgs_since=_msgs_since,
                        speed=sequence_options["speed"], land_at_end=land_at_end,
                        cancelled=cancelled)


def _set_loiter():
    client = find_service(ros_node, "/set_mode", SetMode)
    if client is not None:
        _enter_mode(client, lambda: _snapshot()["state"], "AUTO.LOITER", timeout=3.0)


sequence_options = {"altitude": 15.0, "speed": 5.0}
sequence = CheckpointSequence(_snapshot, _launch_leg, _set_loiter, sitl.to_sim)


def ros_spin():
    rclpy.spin(ros_node)


spin_thread = threading.Thread(target=ros_spin, daemon=True)
spin_thread.start()

# Link GCS PX4 SITL: PX4 (port lokal 18570) mengirim ke UDP 14550. PX4 baru menganggap
# GCS "terhubung" bila menerima HEARTBEAT bertipe MAV_TYPE_GCS. Link ini terpisah dari
# link MAVROS (UDP 14540). Bila QGroundControl sudah memakai 14550, biarkan QGC yang
# mengirim heartbeat (atur PX4_GCS_UDP_PORT=0 untuk menonaktifkan loop ini).
def _gcs_heartbeat_loop():
    port = int(os.environ.get("PX4_GCS_UDP_PORT", "14550"))
    gcs_link["port"] = port
    if port <= 0:
        gcs_link["error"] = "dinonaktifkan (PX4_GCS_UDP_PORT=0)"
        return
    try:
        from pymavlink import mavutil
        conn = mavutil.mavlink_connection(
            f"udpin:0.0.0.0:{port}", source_system=255, source_component=190)
    except Exception as exc:
        gcs_link["error"] = str(exc)
        ros_node.get_logger().warning(
            f"Tidak dapat membuka UDP GCS {port}: {exc}. Mungkin QGroundControl, MAVProxy "
            "atau instance app.py lama masih memakai port itu (cek: sudo ss -lunp | grep %d)." % port)
        return
    gcs_link["bound"] = True
    ros_node.get_logger().info(f"PX4 GCS heartbeat listener aktif pada UDP {port}")
    last_heartbeat = 0.0
    try:
        while rclpy.ok():
            # KURAS seluruh paket yang menumpuk (PX4 mengirim ratusan pesan/detik).
            # Versi lama hanya membaca 1 pesan / 20 ms sehingga Recv-Q membengkak.
            got = False
            while True:
                msg = conn.recv_match(blocking=False)
                if msg is None:
                    break
                got = True
                gcs_link["packets"] += 1
            if got:
                gcs_link["peer"] = getattr(conn, "last_address", None) or gcs_link["peer"] or "learned"
            now = time.monotonic()
            # heartbeat_send hanya valid setelah mavudp mempelajari alamat PX4 (paket pertama diterima)
            if gcs_link["packets"] and now - last_heartbeat >= 1.0:
                conn.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
                gcs_link["heartbeats_sent"] += 1
                last_heartbeat = now
            time.sleep(0.01)
    except Exception as exc:
        gcs_link["error"] = str(exc)
        ros_node.get_logger().error(f"GCS heartbeat berhenti: {exc}")


heartbeat_thread = threading.Thread(target=_gcs_heartbeat_loop, daemon=True)
heartbeat_thread.start()


@app.route("/")
def index():
    return render_template("index.html", destinations=DESTINATIONS, charging_ports=CHARGING_PORTS)


def _euler_deg(q):
    """Quaternion -> (roll, pitch, yaw) derajat."""
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(round(math.degrees(v), 1) for v in (roll, pitch, yaw))


@app.route("/api/status", methods=["GET"])
def api_status():
    data = _snapshot()
    state, gps = data["state"], data["gps"]
    imu = data["imu"]
    roll = pitch = yaw = None
    if imu is not None:
        roll, pitch, yaw = _euler_deg(imu.orientation)
    gps_valid = bool(gps and gps.status.status >= 0 and
                     math.isfinite(gps.latitude) and math.isfinite(gps.longitude))
    disp = sitl.to_display(gps.latitude, gps.longitude) if gps_valid else (None, None)
    return jsonify({
        "connected": bool(state and state.connected),
        "armed": bool(state and state.armed),
        "guided": bool(state and state.guided),
        "mode": state.mode if state else "UNKNOWN",
        "gps_fix": gps_valid,
        "latitude": disp[0] if gps_valid else None,
        "longitude": disp[1] if gps_valid else None,
        "virtual_home": sitl.enabled,
        "sequence": sequence.status,
        "px4_messages": [t for (_, _, t) in list(px4_msgs)[-5:]],
        "raw_latitude": gps.latitude if gps_valid else None,
        "raw_longitude": gps.longitude if gps_valid else None,
        "relative_altitude": data["relative_altitude"],
        "roll": roll, "pitch": pitch, "yaw": yaw,
        "state_topic": data["state_topic"],
        "gps_topic": data["gps_topic"],
        "altitude_topic": data["alt_topic"],
        "mavros_prefix": detect_prefix(ros_node),
        "state_age": (time.monotonic() - data["state_time"]) if data["state_time"] else None,
    })


@app.route("/api/diagnostics", methods=["GET"])
def api_diagnostics():
    """Ringkasan untuk debugging koneksi MAVROS <-> PX4."""
    data = _snapshot()
    state = data["state"]
    topics = sorted(n for n, _ in ros_node.get_topic_names_and_types()
                    if n.endswith("/state") or "global_position" in n)
    services = sorted(n for n, _ in ros_node.get_service_names_and_types()
                      if n.endswith(("/cmd/arming", "/cmd/takeoff", "/set_mode", "/mission/push")))
    hints = []
    if state is None:
        hints.append("Belum ada pesan State dari MAVROS. Jalankan scripts/launch_mavros.sh dan pastikan PX4 SITL aktif.")
    elif not state.connected:
        hints.append("MAVROS hidup tetapi FCU belum terkoneksi: periksa fcu_url (harus udp://:14540@127.0.0.1:14580).")
    if gcs_link["error"]:
        hints.append(f"Link GCS: {gcs_link['error']}")
    elif gcs_link["bound"] and not gcs_link["packets"]:
        hints.append("Port GCS terbuka tetapi PX4 belum mengirim apa pun ke UDP 14550.")
    return jsonify({
        "mavros_prefix": detect_prefix(ros_node),
        "state_topic": data["state_topic"],
        "fcu_connected": bool(state and state.connected),
        "mode": state.mode if state else None,
        "ros_topics": topics, "ros_services": services,
        "gcs_link": gcs_link, "hints": hints,
    })


@app.route("/api/arm", methods=["POST"])
def api_arm():
    v = _snapshot()
    if not v["state"] or not v["state"].connected:
        return _json_result((False, "FCU belum terkoneksi. ARM dibatalkan."))
    sequence.cancel()
    return _json_result(_run_command(execute_arm))


@app.route("/api/disarm", methods=["POST"])
def api_disarm():
    sequence.cancel()
    return _json_result(_run_command(execute_disarm, wait=15.0))


@app.route("/api/kill", methods=["POST"])
def api_kill():
    sequence.cancel()
    return _json_result(_run_command(execute_killswitch, wait=15.0))


@app.route("/api/takeoff", methods=["POST"])
def api_takeoff():
    data = request.get_json(silent=True) or {}
    try:
        altitude = float(data.get("altitude", 10.0))
    except (TypeError, ValueError):
        return _json_result((False, "Altitude harus berupa angka."))
    if not 1 <= altitude <= 120:
        return _json_result((False, "Altitude takeoff harus 1–120 meter."))
    v = _snapshot()
    if not v["state"] or not v["state"].connected:
        return _json_result((False, "FCU belum terkoneksi. Takeoff dibatalkan."))
    if not v["state"].armed:
        return _json_result((False, "Drone belum armed. Loloskan preflight checks terlebih dahulu."))
    sequence.cancel()
    return _json_result(_run_command(execute_takeoff, altitude))


@app.route("/api/land", methods=["POST"])
def api_land():
    sequence.cancel()
    return _json_result(_run_command(execute_land, wait=15.0))


@app.route("/api/rtl", methods=["POST"])
def api_rtl():
    sequence.cancel()
    return _json_result(_run_command(execute_rtl, wait=15.0))


def _indices(data):
    raw = data.get("indices", [])
    if not isinstance(raw, list):
        raise ValueError("indices harus berupa list.")
    return [int(i) for i in raw]


@app.route("/api/mission/plan", methods=["POST"])
def api_mission_plan():
    """Pratinjau rute (tanpa menyentuh drone): urutan klik user + charging port otomatis."""
    try:
        route = plan_route(_indices(request.get_json(silent=True) or {}))
    except (TypeError, ValueError) as exc:
        return jsonify({"success": False, "message": str(exc), "route": []}), 400
    return jsonify({"success": True, "route": route})


@app.route("/api/mission/start", methods=["POST"])
def api_mission_start():
    data = request.get_json(silent=True) or {}
    try:
        altitude = float(data.get("altitude", 15.0))
        speed = float(data.get("speed", 5.0))
        wait_s = float(data.get("charge_wait", 10.0))
        indices = _indices(data)
    except (TypeError, ValueError):
        return _json_result((False, "Altitude, kecepatan, waktu tunggu, atau tujuan tidak valid."))
    sequence.cancel()
    sequence_options.update(altitude=altitude, speed=speed)
    return _json_result(sequence.start(indices, wait_s))


@app.route("/api/mission/clear", methods=["POST"])
def api_mission_clear():
    sequence.cancel()
    return _json_result(_run_command(execute_clear_mission, wait=15.0))


if __name__ == "__main__":
    print("PX4 MAVROS GCS tersedia di http://localhost:5000")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
