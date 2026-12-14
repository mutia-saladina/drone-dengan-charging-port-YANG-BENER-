import time
from mavros_msgs.srv import CommandBool
from modules.ros_names import find_service


def _wait(future, timeout=8.0):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done():
        return None
    try:
        return future.result()
    except Exception:
        return None


def execute_arm(node):
    # PX4 arming is requested directly. Do not send ArduPilot-only GUIDED mode.
    client = find_service(node, "/cmd/arming", CommandBool)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /cmd/arming tidak tersedia. Periksa namespace MAVROS."
    req = CommandBool.Request()
    req.value = True
    result = _wait(client.call_async(req))
    if result is None:
        return False, "Timeout menunggu respons PX4 dari /cmd/arming."
    if result.success:
        return True, "PX4 menerima perintah ARM."
    return False, "PX4 menolak ARM. Periksa Preflight Fail pada terminal PX4; backend tidak melewati pemeriksaan keselamatan."
