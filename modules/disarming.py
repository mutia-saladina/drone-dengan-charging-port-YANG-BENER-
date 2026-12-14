import time
from mavros_msgs.srv import CommandBool
from modules.ros_names import find_service


def execute_disarm(node):
    client = find_service(node, "/cmd/arming", CommandBool)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /cmd/arming tidak tersedia."
    req = CommandBool.Request(); req.value = False
    future = client.call_async(req)
    deadline = time.monotonic() + 8.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done(): return False, "Timeout menunggu respons DISARM dari PX4."
    result = future.result()
    return (True, "Perintah DISARM diterima PX4.") if result and result.success else (False, "PX4 menolak DISARM.")
