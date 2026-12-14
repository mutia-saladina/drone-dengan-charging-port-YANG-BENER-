# PX4 SITL Ground Control Station (Flask + ROS 2 + MAVROS)

## Urutan menjalankan (penting: ikuti urutannya)

Terminal 1 – PX4 SITL (home di Bandung; tanpa ini drone muncul di Zurich):
```bash
cd ~/drone_px4_mavros_fixed_v8
./scripts/launch_px4_sitl.sh
```

Terminal 2 – MAVROS (pakai skrip, fcu_url sudah benar):
```bash
cd ~/drone_px4_mavros_fixed_v8
./scripts/launch_mavros.sh
```
Tunggu log `CON: Got HEARTBEAT, connected. FCU: PX4 Autopilot`.

Terminal 3 – Backend GCS (telemetry dashboard diambil dari backend; ROSBridge TIDAK diperlukan lagi):
```bash
cd ~/drone_px4_mavros_fixed_v8
source /opt/ros/humble/setup.bash
python3 -m pip install -r requirements.txt
python3 app.py
```
Buka `http://localhost:5000`. Diagnostik: `http://localhost:5000/api/diagnostics` atau `./scripts/check_connection.sh`.

## Virtual home SITL (v8)
Bila PX4 SITL mulai di luar Bandung (default Zurich), dashboard otomatis memetakan titik awal drone ke Puskesmas Dago dan menerjemahkan waypoint ke koordinat SITL (selisih dalam meter). Status menampilkan `SITL VIRTUAL HOME (Dago)`. Atur dengan env `SITL_VIRTUAL_HOME=auto|on|off`. Koordinat asli tetap ada di `/api/status` (`raw_latitude`, `raw_longitude`); QGroundControl tetap menampilkan Zurich.

## Mendarat di tiap checkpoint (v13)
Drone mendarat di setiap tujuan dan charging port, menunggu (bawaan 10 dtk), lalu takeoff bila masih ada checkpoint berikutnya. Biarkan `app.py` berjalan selama misi.

## Perbaikan v9: PX4 tetap di AUTO.LOITER
Urutan lama (upload → ARM → AUTO.MISSION, sekali coba) bisa ditolak karena health check PX4 belum memuat hasil validasi mission. Urutan baru: upload → AUTO.MISSION (saat disarmed) → ARM, dengan percobaan ulang. Bila ARM gagal, mode dikembalikan ke AUTO.LOITER.

## Alur mission (v4)
1. Cukup tekan **UPLOAD & START MISSION**: bila belum ARM, backend meng-ARM otomatis setelah mission terunggah dan mode AUTO.MISSION aktif. Sebelumnya cukup **ARM**. Takeoff otomatis (item `NAV_TAKEOFF` di awal mission, ke altitude waypoint) bila drone masih di tanah; tidak perlu tombol TAKEOFF. PX4 akan auto-disarm bila tidak takeoff dalam ±10 dtk setelah ARM (`COM_DISARM_PRE_FLIGHT`), jadi tekan START segera.
2. Tekan tombol tujuan (Puskesmas Dago, RS Boromeus, RS Hasan Sadikin) sesuai urutan kunjungan. Charging port tidak punya tombol; satu charging port disisipkan otomatis di antara dua tujuan (yang tambahan jaraknya paling kecil). Contoh: Dago lalu Boromeus → Dago > Charging Port B > Boromeus.
3. UPLOAD & START MISSION. 
4. HAPUS TUJUAN TERAKHIR membatalkan klik terakhir; HAPUS MISI mengosongkan daftar sekaligus mission di PX4 (`/mission/clear`).
Pratinjau rute: `POST /api/mission/plan {"indices":[0,1]}`.

## Penyebab masalah koneksi yang diperbaiki (v3)
1. **Heartbeat GCS tidak pernah terkirim.** Kode lama membaca `conn.port.last_address`, atribut yang tidak ada pada socket pymavlink, sehingga PX4 selalu melaporkan `gcs_connection_lost: True`. Sekarang heartbeat dikirim setelah paket PX4 pertama diterima.
2. **Socket UDP 14550 menumpuk** (Recv-Q ratusan KB) karena loop hanya membaca 1 pesan per 20 ms. Sekarang seluruh antrean dikuras tiap siklus.
3. **Namespace MAVROS dideteksi otomatis** (`/mavros/...` atau tanpa namespace) untuk topic, service, dan dashboard (ROSBridge).
4. **fcu_url PX4 SITL**: gunakan `udp://:14540@127.0.0.1:14580` (14580 = port lokal link onboard PX4), lewat `scripts/launch_mavros.sh`.
5. Pesan status di dashboard membedakan "MAVROS tidak terdeteksi" vs "PX4 belum terhubung".

## Bila `python3` lain sudah memegang UDP 14550
`sudo ss -lunp | grep 14550` lalu `kill <pid>` bila itu `app.py` lama. Jika memakai QGroundControl, jalankan backend dengan `PX4_GCS_UDP_PORT=0 python3 app.py` (QGC yang mengirim heartbeat GCS).

## Catatan keselamatan / preflight
Backend tidak menonaktifkan arming checks. `pre_flight_checks_pass: False` yang tersisa setelah heartbeat GCS aktif harus diperiksa di konsol PX4 (`commander check`, `listener battery_status`). Hanya uji di SITL.
