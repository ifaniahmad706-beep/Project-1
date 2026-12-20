#!/usr/bin/env bash
# Jalankan track.sdf dengan kamera GUI langsung menghadap arena dari atas.
# Pakai:  bash ~/sim_track/scripts/run_track.sh
# Opsi:   TINGGI=6 bash run_track.sh   (tinggi kamera, meter; default 4.5)

WORLD_DIR="$HOME/sim_track/worlds"
TINGGI="${TINGGI:-4.5}"

cd "$WORLD_DIR" || { echo "Folder $WORLD_DIR tidak ada"; exit 1; }

gz sim -r track.sdf &
GZ_PID=$!
trap 'kill $GZ_PID 2>/dev/null' INT TERM

# Orientasi: kamera menghadap ke bawah, atas layar = +Y, kanan layar = +X
# (sama seperti gambar rute). Posisi: tepat di atas pusat lapangan.
REQ="pose: {position: {x: 0, y: 0, z: $TINGGI}, orientation: {x: -0.5, y: 0.5, z: 0.5, w: 0.5}}"

# Tunggu GUI siap, coba sampai 40 detik
for i in $(seq 1 40); do
  sleep 1
  if gz service -s /gui/move_to/pose \
       --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
       --timeout 1000 --req "$REQ" 2>/dev/null | grep -q "true"; then
    echo "Kamera dipindah ke atas arena (tinggi ${TINGGI} m)."
    break
  fi
done

wait $GZ_PID
