import time
from mavros_msgs.srv import CommandTOL
from modules.ros_names import find_service


def execute_takeoff(node, altitude=10.0):
    client = find_service(node, "/cmd/takeoff", CommandTOL)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /cmd/takeoff tidak tersedia."
    req = CommandTOL.Request()
    req.min_pitch = 0.0
    req.yaw = 0.0
    req.latitude = 0.0
    req.longitude = 0.0
    req.altitude = float(altitude)
    future = client.call_async(req)
    deadline = time.monotonic() + 10.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done(): return False, "Timeout menunggu respons TAKEOFF dari PX4."
    result = future.result()
    return (True, f"Perintah TAKEOFF {altitude:g} m diterima PX4.") if result and result.success else (False, "PX4 menolak TAKEOFF. Pastikan sudah armed dan mode/estimasi posisi memenuhi syarat.")
