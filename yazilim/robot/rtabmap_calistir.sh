#!/bin/bash
# RTAB-Map'i döngüde çalıştırır. Hangi haritayla, hangi kipte açılacağını her açılışta
# ~/altay_haritalar/aktif.json dosyasından okur (harita_yonetim.py):
#   YENI      boş haritadan başlar (veritabanı silinir), harita büyür
#   GENISLET  kayıtlı haritayı yükler, robot kendini bulunca yeni yerler eklenir
#   KONUM     kayıtlı haritayı yükler, harita değişmez, robot sadece kendini bulur
# Panelden harita seçilince / kaydedilince RTAB-Map SIGINT ile kapatılır (veritabanını diske yazar),
# bu döngü yeni ayarla yeniden açar. Çökerse de 2 sn sonra yeniden açar (harita silinmez).
# altay_baslat.sh çağırır; altay_durdur.sh kapatır.
#
# Odometri ZED'in odom KONUSUNDAN değil TF'ten (odom -> base_link) alınıyor. Sebep: ZED'in odom mesajındaki
# kovaryans bazen bozuk geliyor ve RTAB-Map "Linear information Y should not be null" hatasıyla çöküyordu (4 Kasım).
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
KLASOR="$(cd "$(dirname "$0")" && pwd)"

panel_log() {   # panelin terminaline yaz
  curl -s -m 1 -X POST http://localhost:8000/api/log -H 'Content-Type: application/json' \
       -d "$(python3 -c 'import json,sys; print(json.dumps({"m": sys.argv[1], "s": sys.argv[2]}))' "$1" "$2")" >/dev/null 2>&1
}

# Döngü kapatma (aynı yeri tekrar görünce haritayı düzeltme) daha sık ve daha çok özellikle yapılsın (4 Kasım):
#   DetectionRate 2: saniyede 2 kez kontrol; Linear/AngularUpdate: 5 cm ya da ~3 derece hareketle yeni düğüm;
#   Kp/MaxFeatures 1000: yer tanıma için daha çok görsel özellik.
#   17 Kasım: 2 Hz ve 5 cm ile 10 dakikalık harita 1.3 GB oldu; kapanışta diske yazması ve açılışta yüklemesi
#   dakikalar sürüyordu. Şimdi saniyede 1 kez, 10 cm ya da ~6 derece hareketle yeni düğüm; görüntüler veritabanına
#   yarı çözünürlükte yazılıyor (ImagePostDecimation 2, yer tanıma özellikleri tam görüntüden çıkarılıyor).
#   24 Kasım: robot dururken bile veritabanı saniyede ~2 MB büyüyordu (20 sn'de 23 düğüm, odometri hiç oynamadan).
#   Sebep: RTAB-Map hareket yokken yeni düğümü haritaya eklemiyor ama Mem/NotLinkedNodesKept varsayılanı (true)
#   yüzünden atılan düğümü yine de veritabanına yazıyordu. Kapatıldı. Derinlik de 32 bit PNG yerine 16 bit RVL
#   biçiminde yazılıyor (Mem/SaveDepth16Format true): düğüm başına çok daha küçük, 65 m üstü derinlik zaten yok.
#   8 Aralık: Vis/MinInliers 25 (varsayılan 20): bir yeri "tanıdım" demek için daha çok ortak görsel özellik
#   gereksin. Atölyenin birbirine benzeyen beyaz duvarlarında robot kendini yanlış yerde buluyordu.
DONGU="--Rtabmap/DetectionRate 1 --RGBD/LinearUpdate 0.1 --RGBD/AngularUpdate 0.1 --Kp/MaxFeatures 1000 --RGBD/OptimizeMaxError 3 --Mem/ImagePostDecimation 2 --Mem/NotLinkedNodesKept false --Mem/SaveDepth16Format true --Vis/MinInliers 25"
# Haritaya işlenen en uzak mesafe 3 m (önce 4 m). Uzakta stereo derinlik daha hatalı; camdaki yansımalar da
# genelde uzakta göründüğü için camın arkasında oluşan hayali oda küçülür.
IZGARA="--Reg/Force3DoF true --Grid/CellSize 0.05 --Grid/RangeMax 3.0 --Grid/MaxGroundHeight 0.03 --Grid/MaxObstacleHeight 0.55 --Grid/RayTracing true"

sayi=0
while true; do
  [ -f /tmp/altay_rtabmap_dur ] && exit 0
  # Önceki RTAB-Map tamamen kapanmadan yenisi açılmasın (24 Kasım: yeni harita açınca eski harita da
  # yayınlanmaya devam ediyor, panelde ikisi sırayla görünüyordu). Büyük harita diske yazılırken uzun
  # sürebilir: 60 sn bekle, kapanmazsa zorla kapat.
  for i in $(seq 60); do pgrep -f "lib/rtabmap_slam/rtabmap" >/dev/null || break; sleep 1; done
  if pgrep -f "lib/rtabmap_slam/rtabmap" >/dev/null; then
    echo "== $(date '+%T') eski RTAB-Map kapanmadı, zorla kapatılıyor"
    pkill -KILL -f "lib/rtabmap_slam/rtabmap"; sleep 1
  fi
  eval "$(python3 "$KLASOR/harita_yonetim.py" rtabmap_ayar)"
  case "$MOD" in
    KONUM)    KIP="--Mem/IncrementalMemory false --Mem/InitWMWithAllNodes true"; LOC=true ;;
    GENISLET) KIP="--Mem/IncrementalMemory true --Mem/InitWMWithAllNodes true";  LOC=false ;;
    *)        KIP="--Mem/IncrementalMemory true";                               LOC=false ;;
  esac
  echo "== $(date '+%T') RTAB-Map açılıyor: $HAD ($MOD) $DB"
  echo "$(date +%s.%N) $MOD $HID" > /tmp/altay_rtabmap_baslangic
  # sigterm_timeout: kapanırken RTAB-Map'e veritabanını yazması için 20 sn ver (varsayılan 5 sn, büyük haritada yetmez)
  ros2 launch rtabmap_launch rtabmap.launch.py \
    rtabmap_args:="$SIL $IZGARA $DONGU $KIP" \
    database_path:="$DB" localization:=$LOC \
    rgb_topic:=/zed/zed_node/rgb/color/rect/image \
    depth_topic:=/zed/zed_node/depth/depth_registered \
    camera_info_topic:=/zed/zed_node/rgb/color/rect/camera_info \
    frame_id:=base_link visual_odometry:=false \
    odom_frame_id:=odom odom_tf_linear_variance:=0.001 odom_tf_angular_variance:=0.05 \
    approx_sync:=true qos:=1 wait_for_transform:=0.5 rviz:=false rtabmap_viz:=false \
    sigterm_timeout:=20 sigkill_timeout:=10
  kod=$?
  [ -f /tmp/altay_rtabmap_dur ] && exit 0
  if [ -f /tmp/altay_rtabmap_yeniden ]; then            # panelden istendi: çökme değil
    mesaj="$(cat /tmp/altay_rtabmap_yeniden)"; rm -f /tmp/altay_rtabmap_yeniden
    echo "== $(date '+%T') RTAB-Map isteyerek yeniden açılıyor: $mesaj"
    panel_log "$mesaj" "basari"
    sleep 1
  else
    sayi=$((sayi + 1))
    echo "== $(date '+%T') RTAB-Map kapandı (kod $kod), 2 sn sonra yeniden başlatılıyor ($sayi. kez)"
    panel_log "RTAB-Map çöktü, yeniden başlatılıyor ($sayi. kez). Harita silinmedi; robot kendini yeniden bulana kadar konumsuz" "hata"
    sleep 2
  fi
done
