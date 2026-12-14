"""Virtual home untuk SITL.

PX4 SITL sering mulai di Zurich (47.3979, 8.5461). Modul ini memetakan titik awal drone
(fix GPS pertama) ke Puskesmas Dago, sehingga dashboard menampilkan drone di Bandung dan
waypoint Bandung diterjemahkan ke koordinat SITL (selisih dihitung dalam meter, bukan derajat).

Mode (env SITL_VIRTUAL_HOME): auto (default; aktif hanya bila drone >100 km dari Dago),
on (selalu), off (nonaktif). Otomatis mati bila PX4 sudah mulai di dekat Dago.
"""
import math
import os
import threading

ANCHOR = {"lat": -6.87576830135776, "lon": 107.61854693891206}  # Puskesmas Dago
_M = 111320.0  # meter per derajat lintang
NEAR_M = 100_000.0


def _haversine(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 2 * 6371000.0 * math.asin(math.sqrt(h))


class SitlOffset:
    def __init__(self):
        self.mode = os.environ.get("SITL_VIRTUAL_HOME", "auto").lower()
        self.home = None        # titik awal drone di koordinat SITL
        self.enabled = False
        self._lock = threading.Lock()

    def update(self, lat, lon):
        """Panggil untuk setiap fix GPS mentah."""
        if not (math.isfinite(lat) and math.isfinite(lon)) or (abs(lat) < 1e-7 and abs(lon) < 1e-7):
            return
        with self._lock:
            near = _haversine(lat, lon, ANCHOR["lat"], ANCHOR["lon"]) < NEAR_M
            if self.mode == "off" or (near and self.mode != "on"):
                self.home, self.enabled = None, False
            elif self.home is None:
                self.home, self.enabled = {"lat": lat, "lon": lon}, True

    def to_display(self, lat, lon):
        """Koordinat SITL -> koordinat peta (Bandung)."""
        h = self.home
        if not self.enabled or h is None:
            return lat, lon
        dn = (lat - h["lat"]) * _M
        de = (lon - h["lon"]) * _M * math.cos(math.radians(h["lat"]))
        return (ANCHOR["lat"] + dn / _M,
                ANCHOR["lon"] + de / (_M * math.cos(math.radians(ANCHOR["lat"]))))

    def to_sim(self, lat, lon):
        """Koordinat peta (Bandung) -> koordinat SITL."""
        h = self.home
        if not self.enabled or h is None:
            return lat, lon
        dn = (lat - ANCHOR["lat"]) * _M
        de = (lon - ANCHOR["lon"]) * _M * math.cos(math.radians(ANCHOR["lat"]))
        return (h["lat"] + dn / _M, h["lon"] + de / (_M * math.cos(math.radians(h["lat"]))))
