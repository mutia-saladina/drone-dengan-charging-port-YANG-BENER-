"""Upload waypoint missions to PX4 through MAVROS services."""
import math
import time

from mavros_msgs.msg import Waypoint
from mavros_msgs.srv import CommandBool, SetMode, WaypointClear, WaypointPush
from modules.ros_names import find_service

# Tujuan yang bisa dipilih user (punya tombol di dashboard).
DESTINATIONS = [
    {"name": "Puskesmas Dago", "lat": -6.87576830135776, "lon": 107.61854693891206},
    {"name": "RS Boromeus", "lat": -6.893803770314369, "lon": 107.61373334076362},
    {"name": "RS Hasan Sadikin", "lat": -6.898054430226678, "lon": 107.59833358123993},
]
# Charging port TIDAK punya tombol; disisipkan otomatis di antara dua tujuan.
CHARGING_PORTS = [
    {"name": "Charging Port A", "lat": -6.89549759345271, "lon": 107.60526619014088},
    {"name": "Charging Port B", "lat": -6.884194981180113, "lon": 107.61542724063806},
]
LOCATIONS = DESTINATIONS  # kompatibilitas nama lama


def _dist(a, b):
    """Jarak haversine (meter)."""
    r = 6371000.0
    p1, p2 = math.radians(a["lat"]), math.radians(b["lat"])
    dp, dl = p2 - p1, math.radians(b["lon"] - a["lon"])
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(h))


def plan_route(indices):
    """Susun rute sesuai urutan klik user.

    Di antara dua tujuan berurutan disisipkan SATU charging port: yang paling kecil
    tambahan jaraknya (jarak A->port + port->B). Contoh: Puskesmas Dago, RS Boromeus
    -> Puskesmas Dago > Charging Port B > RS Boromeus.
    Mengembalikan list dict {name, lat, lon, kind} dengan kind 'destination'/'charging'.
    """
    picked = []
    for i in indices:
        i = int(i)
        if not 0 <= i < len(DESTINATIONS):
            raise ValueError("Indeks tujuan tidak valid.")
        picked.append(DESTINATIONS[i])
    route = []
    for n, dest in enumerate(picked):
        if n > 0:
            prev = picked[n - 1]
            port = min(CHARGING_PORTS, key=lambda p: _dist(prev, p) + _dist(p, dest))
            route.append({**port, "kind": "charging"})
        route.append({**dest, "kind": "destination"})
    return route


def _wait(future, timeout=12.0):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done(): return None
    try: return future.result()
    except Exception: return None


MAX_START_DISTANCE_M = 5000.0  # jarak maks drone -> tujuan pertama
AIRBORNE_ALT = 1.5  # meter relatif; di atas ini drone dianggap sudah terbang


def _validate(state, gps):
    """Syarat mission: FCU connected + GPS valid. Bila belum ARM, ARM dilakukan otomatis
    setelah mission terunggah dan mode AUTO.MISSION aktif."""
    if state is None or not state.connected:
        return False, "FCU belum terkoneksi ke MAVROS."
    if gps is None or gps.status.status < 0:
        return False, "GPS belum memiliki fix valid."
    if not (math.isfinite(gps.latitude) and math.isfinite(gps.longitude)):
        return False, "Koordinat GPS tidak valid."
    if abs(gps.latitude) < 1e-7 and abs(gps.longitude) < 1e-7:
        return False, "GPS masih berada pada koordinat nol."
    return True, "Prasyarat mission terpenuhi."


MAX_LEG_M = 800.0  # leg lebih panjang dipecah menjadi titik antara


def _densify(start, points, max_leg=MAX_LEG_M):
    """Pecah leg panjang (start->p1->p2...) menjadi segmen <= max_leg dengan titik antara."""
    out, prev = [], start
    for p in points:
        d = _dist(prev, p)
        n = max(1, math.ceil(d / max_leg))
        for k in range(1, n):
            f = k / n
            out.append({"name": "Titik antara",
                        "lat": prev["lat"] + (p["lat"] - prev["lat"]) * f,
                        "lon": prev["lon"] + (p["lon"] - prev["lon"]) * f})
        out.append(p)
        prev = p
    return out


def _build_waypoint(location, altitude):
    wp = Waypoint()
    wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
    wp.command = 16  # MAV_CMD_NAV_WAYPOINT
    wp.is_current = False
    wp.autocontinue = True
    # Titik antara tidak perlu berhenti; tujuan dan charging port tetap hold 3 detik.
    wp.param1 = 0.0 if location.get("name") == "Titik antara" else 3.0
    wp.param2 = 2.0; wp.param3 = 0.0; wp.param4 = 0.0
    wp.x_lat = float(location["lat"])
    wp.y_long = float(location.get("lon", location.get("lng")))
    wp.z_alt = float(altitude)
    return wp


def _build_speed(speed):
    """MAV_CMD_DO_CHANGE_SPEED: kecepatan jelajah (ground speed) untuk seluruh mission."""
    wp = Waypoint()
    wp.frame = 2  # MAV_FRAME_MISSION (perintah tanpa posisi)
    wp.command = 178  # MAV_CMD_DO_CHANGE_SPEED
    wp.is_current = False
    wp.autocontinue = True
    wp.param1 = 1.0  # ground speed
    wp.param2 = float(speed)  # m/s
    wp.param3 = -1.0  # throttle tidak diubah
    wp.param4 = 0.0
    return wp


def _build_land(location):
    """MAV_CMD_NAV_LAND di charging port."""
    wp = _build_waypoint(location, 0.0)
    wp.command = 21
    wp.param1 = 0.0; wp.param2 = 0.0; wp.param4 = float("nan")
    return wp


def _build_takeoff(gps, altitude):
    """Item pertama mission: MAV_CMD_NAV_TAKEOFF di posisi GPS saat ini."""
    wp = Waypoint()
    wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
    wp.command = 22  # MAV_CMD_NAV_TAKEOFF
    wp.is_current = False
    wp.autocontinue = True
    wp.param1 = 0.0; wp.param2 = 0.0; wp.param3 = 0.0; wp.param4 = float("nan")
    wp.x_lat = float(gps.latitude)
    wp.y_long = float(gps.longitude)
    wp.z_alt = float(altitude)
    return wp


def execute_waypoints(node, state, gps, relative_altitude, locations, altitude=15.0, transform=None,
                      state_getter=None, msgs_since=None, speed=5.0,
                      land_at_end=False, cancelled=None):
    cancelled = cancelled or (lambda: False)
    ok, message = _validate(state, gps)
    if not ok: return False, message
    if transform:  # koordinat peta -> koordinat SITL (virtual home)
        locations = [dict(l, **dict(zip(("lat", "lon"), transform(float(l["lat"]), float(l.get("lon", l.get("lng"))))))) for l in locations]
    if not locations: return False, "Daftar waypoint kosong."
    try: altitude = float(altitude)
    except (TypeError, ValueError): return False, "Altitude waypoint tidak valid."
    if not 3.0 <= altitude <= 120.0:
        return False, "Altitude waypoint harus 3–120 meter."
    try: speed = float(speed)
    except (TypeError, ValueError): return False, "Kecepatan tidak valid."
    if not 1.0 <= speed <= 30.0:
        return False, "Kecepatan harus 1–30 m/s."
    for item in locations:
        try:
            lat = float(item["lat"]); lon = float(item.get("lon", item.get("lng")))
            if not (-90 <= lat <= 90 and -180 <= lon <= 180): raise ValueError
        except (KeyError, TypeError, ValueError):
            return False, "Ada koordinat waypoint yang tidak valid."

    clear_client = find_service(node, "/mission/clear", WaypointClear)
    push_client = find_service(node, "/mission/push", WaypointPush)
    mode_client = find_service(node, "/set_mode", SetMode)
    for client, label in ((clear_client, "/mission/clear"), (push_client, "/mission/push"), (mode_client, "/set_mode")):
        if client is None or not client.wait_for_service(timeout_sec=4.0):
            return False, f"Service {label} tidak tersedia."

    clear_result = _wait(clear_client.call_async(WaypointClear.Request()))
    if clear_result is None or not clear_result.success:
        return False, "Gagal membersihkan mission lama."
    # Pengaman: SITL bawaan PX4 berada di Zurich. Jangan kirim mission bila drone jauh dari rute.
    jarak = _dist({"lat": gps.latitude, "lon": gps.longitude}, locations[0])
    if jarak > MAX_START_DISTANCE_M:
        return False, (f"Drone berjarak {jarak/1000:.0f} km dari tujuan pertama (posisi drone "
                       f"{gps.latitude:.4f}, {gps.longitude:.4f}). Jalankan PX4 SITL dengan "
                       "./scripts/launch_px4_sitl.sh agar home berada di Bandung, lalu coba lagi.")

    locations = _densify({"lat": gps.latitude, "lon": gps.longitude}, locations)

    # Drone masih di tanah -> sisipkan TAKEOFF otomatis sebagai item pertama.
    on_ground = relative_altitude is None or relative_altitude < AIRBORNE_ALT
    items = []
    if on_ground:
        items.append(_build_takeoff(gps, altitude))
    items.append(_build_speed(speed))  # setelah takeoff, sebelum waypoint pertama
    items.extend(_build_waypoint(item, altitude) for item in locations)
    if land_at_end:
        items.append(_build_land(locations[-1]))
    items[0].is_current = True
    req = WaypointPush.Request()
    req.start_index = 0
    req.waypoints = items
    push_result = _wait(push_client.call_async(req), timeout=20.0)
    if push_result is None or not push_result.success or push_result.wp_transfered != len(items):
        return False, "Upload waypoint gagal/tidak lengkap; mode AUTO.MISSION tidak diaktifkan."
    t0 = time.monotonic()
    live = state_getter or (lambda: state)

    # URUTAN PENTING: pilih AUTO.MISSION DULU, baru ARM.
    # - Saat disarmed, PX4 selalu menerima pergantian mode.
    # - Saat armed, PX4 menolak AUTO.MISSION bila hasil validasi mission belum masuk ke
    #   health check (diperbarui sekitar 10x/detik), jadi perintahnya perlu diulang.
    if cancelled():
        return False, "Mission dibatalkan."
    if not _enter_mode(mode_client, live, "AUTO.MISSION"):
        now_mode = live().mode if live() else "?"
        return False, _with_px4_msgs(
            f"PX4 tidak masuk AUTO.MISSION (mode saat ini: {now_mode}). Mission kemungkinan ditolak; "
            "jalankan `commander check` di pxh>.", msgs_since, t0)

    if not (live() and live().armed):
        error = _arm_with_retry(node, live, cancelled=cancelled)
        if error:
            # Jangan tinggalkan drone di AUTO.MISSION: ARM berikutnya akan langsung menerbangkannya.
            _enter_mode(mode_client, live, "AUTO.LOITER", timeout=3.0)
            return False, _with_px4_msgs(error, msgs_since, t0)
        if not _wait_until(lambda: live() and live().mode == "AUTO.MISSION", 3.0):
            return False, _with_px4_msgs(
                f"Drone armed tetapi keluar dari AUTO.MISSION (mode saat ini: {live().mode}).", msgs_since, t0)
    names = " → ".join(item.get("name", "Waypoint") for item in locations)
    prefix = f"Takeoff otomatis ke {altitude:g} m → " if on_ground else ""
    return True, f"Mission berjalan (mode AUTO.MISSION, {speed:g} m/s). {prefix}{names}"


def _enter_mode(mode_client, live, mode, timeout=6.0):
    """Kirim set_mode berulang sampai State MAVROS benar-benar menunjukkan mode tersebut."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = mode
        _wait(mode_client.call_async(req), timeout=3.0)
        # mode_sent hanya berarti terkirim. State datang ±1 Hz, jadi tunggu lebih dari 1 dtk.
        if _wait_until(lambda: live() and live().mode == mode, 1.2):
            return True
    return False


def _arm_with_retry(node, live, timeout=6.0, cancelled=lambda: False):
    """ARM dengan percobaan ulang. Mengembalikan None bila berhasil, atau pesan error."""
    client = find_service(node, "/cmd/arming", CommandBool)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return "Service /cmd/arming tidak tersedia."
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cancelled():
            return "Mission dibatalkan."
        req = CommandBool.Request()
        req.value = True
        result = _wait(client.call_async(req), timeout=8.0)
        if result is not None and result.success:
            if _wait_until(lambda: live() and live().armed, 4.0):
                return None
            return "ARM diterima tetapi drone tidak berstatus armed."
        time.sleep(0.5)
    return "PX4 menolak ARM (periksa preflight checks)."


def _wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.1)
    return bool(cond())


def _with_px4_msgs(text, msgs_since, t0):
    msgs = msgs_since(t0) if msgs_since else []
    return (text + " Pesan PX4: " + " | ".join(msgs)) if msgs else (text + " (PX4 tidak mengirim pesan teks; lihat konsol pxh>.)")


def execute_mission_by_indices(node, state, gps, relative_altitude, indices, altitude=15.0, transform=None,
                               state_getter=None, msgs_since=None, speed=5.0):
    if not indices:
        return False, "Belum ada tujuan dipilih. Tekan tombol lokasi terlebih dahulu."
    try:
        route = plan_route(indices)
    except (TypeError, ValueError) as exc:
        return False, str(exc)
    return execute_waypoints(node, state, gps, relative_altitude, route, altitude, transform,
                             state_getter, msgs_since, speed)


def execute_clear_mission(node):
    """Hapus mission yang tersimpan di autopilot (/mission/clear)."""
    client = find_service(node, "/mission/clear", WaypointClear)
    if client is None or not client.wait_for_service(timeout_sec=4.0):
        return False, "Service /mission/clear tidak tersedia."
    result = _wait(client.call_async(WaypointClear.Request()))
    if result is None or not result.success:
        return False, "PX4 gagal menghapus mission."
    return True, "Mission di autopilot dihapus."
