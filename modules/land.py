import time
from mavros_msgs.srv import CommandTOL
from modules.ros_names import find_service


def execute_land(node):
    client = find_service(node, "/cmd/land", CommandTOL)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /cmd/land tidak tersedia."
    req = CommandTOL.Request()
    req.min_pitch = 0.0; req.yaw = 0.0
    req.latitude = 0.0; req.longitude = 0.0; req.altitude = 0.0
    future = client.call_async(req)
    deadline = time.monotonic() + 10.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done(): return False, "Timeout menunggu respons LAND dari PX4."
    result = future.result()
    return (True, "Perintah LAND diterima PX4.") if result and result.success else (False, "PX4 menolak perintah LAND.")
