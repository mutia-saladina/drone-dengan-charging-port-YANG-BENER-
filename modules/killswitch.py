from modules.disarming import execute_disarm


def execute_killswitch(node):
    # This control sends a normal disarm request; it is not a motor-kill override.
    ok, message = execute_disarm(node)
    return ok, ("DISARM darurat diterima PX4." if ok else message)
