#!/usr/bin/env bash
# PX4 SITL dengan posisi home di Bandung (dekat Puskesmas Dago), bukan Zurich (bawaan PX4).
# Ubah PX4_DIR bila folder PX4-Autopilot Anda berbeda.
# PX4_HOME_* hanya berlaku bila Gazebo/PX4 lama sudah mati.
if pgrep -af "gz sim|bin/px4" >/dev/null; then
  echo "Masih ada proses PX4/Gazebo lama:"; pgrep -af "gz sim|bin/px4"
  echo "Matikan dulu:  pkill -f 'gz sim'; pkill -x px4   lalu jalankan ulang skrip ini."; exit 1
fi
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
export PX4_HOME_LAT="${PX4_HOME_LAT:--6.87577}"
export PX4_HOME_LON="${PX4_HOME_LON:-107.61855}"
export PX4_HOME_ALT="${PX4_HOME_ALT:-780}"   # meter di atas permukaan laut
# Batas kecepatan horizontal PX4 (bawaan 12 m/s). HANYA untuk simulasi.
export PX4_PARAM_MPC_XY_VEL_MAX="${PX4_PARAM_MPC_XY_VEL_MAX:-30}"
echo "Home SITL: $PX4_HOME_LAT, $PX4_HOME_LON, $PX4_HOME_ALT m"
cd "$PX4_DIR" && exec make px4_sitl gz_x500
