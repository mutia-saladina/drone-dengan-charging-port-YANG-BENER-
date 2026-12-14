import time
from mavros_msgs.srv import SetMode
from modules.ros_names import find_service


def execute_rtl(node):
    client = find_service(node, "/set_mode", SetMode)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /set_mode tidak tersedia."
    req = SetMode.Request()
    req.base_mode = 0
    req.custom_mode = "AUTO.RTL"  # PX4 custom mode; not ArduPilot RTL
    future = client.call_async(req)
    deadline = time.monotonic() + 8.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done(): return False, "Timeout menunggu respons mode RTL."
    result = future.result()
    return (True, "PX4 menerima permintaan mode AUTO.RTL.") if result and result.mode_sent else (False, "PX4 menolak mode AUTO.RTL.")
