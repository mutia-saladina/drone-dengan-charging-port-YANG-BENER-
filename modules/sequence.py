"""Rute per ruas: mendarat di SETIAP checkpoint, tunggu, lalu takeoff ke ruas berikutnya.

PX4 menolak item TAKEOFF kedua di tengah satu mission, jadi tiap ruas diunggah sebagai
mission tersendiri. Urutan ini diatur backend: app.py harus tetap berjalan.
"""
import threading
import time

from modules.mission import _dist, plan_route

LAND_RADIUS_M = 15.0      # mendarat dianggap sah bila sedekat ini dengan checkpoint
MODE_GRACE_S = 2.5        # armed tetapi bukan AUTO.MISSION selama ini = diambil alih / failsafe


def split_legs(route):
    """Satu ruas per checkpoint (tujuan maupun charging port)."""
    return [[point] for point in route]


class CheckpointSequence:
    def __init__(self, snapshot, launch_leg, set_loiter, transform):
        self.snapshot = snapshot        # () -> dict berisi "state" dan "gps"
        self.launch_leg = launch_leg    # (points, land_at_end, from_ground, cancelled) -> (ok, pesan)
        self.set_loiter = set_loiter    # () -> None
        self.transform = transform      # koordinat peta -> koordinat SITL
        self.status = ""
        self._cancel = threading.Event()
        self._guard = threading.Lock()

    def cancel(self, reason="dibatalkan"):
        with self._guard:
            if not self._cancel.is_set() and self.status:
                self.status = f"Urutan checkpoint {reason}."
            self._cancel.set()

    def start(self, indices, wait_s):
        if not indices:
            return False, "Belum ada tujuan dipilih."
        if not 3.0 <= wait_s <= 600.0:
            return False, "Lama di checkpoint harus 3–600 detik."
        try:
            legs = split_legs(plan_route(indices))
        except (TypeError, ValueError) as exc:
            return False, str(exc)
        self.cancel()
        with self._guard:
            cancel = self._cancel = threading.Event()
            self.status = f"Ruas 1/{len(legs)} dimulai."
        ok, message = self.launch_leg(legs[0], True, False, cancel.is_set)
        if not ok:
            self.status = ""
            return ok, message
        threading.Thread(target=self._run, args=(legs, wait_s, cancel), daemon=True).start()
        return ok, message

    def _say(self, cancel, text):
        with self._guard:
            if not cancel.is_set():
                self.status = text

    def _wait_landing(self, port, cancel):
        """Tunggu drone mendarat dan disarm di checkpoint. False bila urutan harus berhenti."""
        other_since = None
        while not cancel.wait(0.2):
            state = self.snapshot()["state"]
            if state.armed:
                if state.mode == "AUTO.MISSION":
                    other_since = None
                else:
                    other_since = other_since or time.monotonic()
                    if time.monotonic() - other_since > MODE_GRACE_S:
                        self._say(cancel, f"Urutan checkpoint berhenti: mode berubah ke {state.mode}.")
                        return False
                continue
            gps = self.snapshot()["gps"]
            lat, lon = self.transform(port["lat"], port["lon"])
            jarak = _dist({"lat": gps.latitude, "lon": gps.longitude}, {"lat": lat, "lon": lon})
            if jarak > LAND_RADIUS_M:
                self._say(cancel, f"Urutan checkpoint berhenti: disarm {jarak:.0f} m dari {port['name']}.")
                return False
            return True
        return False

    def _run(self, legs, wait_s, cancel):
        total = len(legs)
        for n in range(1, total + 1):
            point = legs[n - 1][-1]
            self._say(cancel, f"Ruas {n}/{total}: menuju {point['name']} untuk mendarat.")
            if not self._wait_landing(point, cancel):
                return
            # Pindah ke LOITER agar tombol ARM manual tidak mengulang mission lama.
            self.set_loiter()
            if n == total:
                self._say(cancel, f"Misi selesai: drone mendarat di {point['name']}.")
                return
            end = time.monotonic() + wait_s
            while time.monotonic() < end:
                self._say(cancel, f"Di {point['name']}: takeoff lagi dalam {end - time.monotonic():.0f} dtk.")
                if cancel.wait(0.5):
                    return
                if self.snapshot()["state"].armed:
                    self._say(cancel, "Urutan checkpoint berhenti: drone di-ARM dari luar urutan.")
                    cancel.set()
                    return
            ok, message = self.launch_leg(legs[n], True, True, cancel.is_set)
            if not ok:
                self._say(cancel, f"Gagal memulai ruas {n + 1}: {message}")
                return
