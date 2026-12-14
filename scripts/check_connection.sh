#!/usr/bin/env bash
# Diagnosa cepat koneksi PX4 <-> MAVROS <-> backend.
source /opt/ros/humble/setup.bash
echo "== Port UDP (PX4: 18570/14580 ; MAVROS: 14540 ; GCS backend: 14550) =="
ss -lunp 2>/dev/null | grep -E '14550|14540|14580|18570' || echo "(tidak ada)"
echo
echo "== Proses python3 yang memegang 14550 (instance app.py lama?) =="
ss -lunp 2>/dev/null | grep ':14550' | grep -o 'pid=[0-9]*' | sort -u || true
echo
echo "== Topic state MAVROS =="
ros2 topic list 2>/dev/null | grep -E '/state$' || echo "(tidak ada topic */state -> MAVROS belum jalan)"
for t in /mavros/state /state; do
  if ros2 topic list 2>/dev/null | grep -qx "$t"; then
    echo "-- $t"; timeout 5 ros2 topic echo "$t" --once --qos-reliability best_effort 2>/dev/null | grep -E 'connected|armed|mode' || echo "(tidak ada data dalam 5 dtk)"
  fi
done
echo
echo "== Diagnostik backend (jalankan app.py dulu) =="
curl -s http://localhost:5000/api/diagnostics | python3 -m json.tool 2>/dev/null || echo "(backend belum jalan)"
