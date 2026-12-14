"""Auto-detect MAVROS namespace (/mavros/... atau tanpa namespace)."""
import time

_CANDIDATES = ("/mavros", "")


def find_service(node, suffix, srv_type, timeout=4.0):
    """Cari service MAVROS berakhiran `suffix` (mis. '/cmd/arming').
    Mengembalikan client yang sudah siap, atau None."""
    deadline = time.monotonic() + timeout
    while True:
        names = {n for n, _ in node.get_service_names_and_types()}
        for prefix in _CANDIDATES:
            full = f"{prefix}{suffix}"
            if full in names:
                return node.create_client(srv_type, full)
        # fallback: namespace lain (mis. /uas1/mavros)
        for n in sorted(names):
            if n.endswith(suffix) and "mavros" in n:
                return node.create_client(srv_type, n)
        if time.monotonic() >= deadline:
            return None
        time.sleep(0.25)


def detect_prefix(node):
    """Prefix topic MAVROS berdasarkan topic 'state' bertipe mavros_msgs/msg/State."""
    for name, types in node.get_topic_names_and_types():
        if name.endswith("/state") and "mavros_msgs/msg/State" in types:
            return name[: -len("/state")]
    return None
