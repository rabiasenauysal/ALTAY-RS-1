#!/bin/bash
# ALTAY RS-1: neyin çalışıp neyin çalışmadığını tek seferde toplar.
# altay_baslat.sh açıkken ve sürücü (ÜÇGEN) açıkken çalıştır:  bash altay_kontrol.sh
# Sonuç: ~/altay_kontrol.txt  (bu dosyayı gönder)

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1          # altay_baslat.sh ile aynı (yoksa çalışan düğümleri göremez)
KLASOR="$(cd "$(dirname "$0")" && pwd)"
LOG="$HOME/altay_loglar"
OUT="$HOME/altay_kontrol.txt"

{
echo "#### ALTAY KONTROL $(date '+%F %T')"

echo; echo "#### 1. Çalışan programlar"
for p in web_panel.py surucu_kol_launcher.py surucu_kol.py zed_camera.launch static_transform_publisher \
         rtabmap harita_panele.py navigation_launch controller_server planner_server bt_navigator \
         velocity_smoother explore; do
  if pgrep -f "$p" >/dev/null; then echo "  VAR  $p"; else echo "  YOK  $p"; fi
done

echo; echo "#### 2. ROS düğümleri"
timeout 8 ros2 node list 2>&1

echo; echo "#### 3. Nav2 düğümlerinin durumu (active olmalı)"
for n in controller_server planner_server bt_navigator behavior_server velocity_smoother smoother_server waypoint_follower; do
  echo -n "  $n: "; timeout 6 ros2 lifecycle get /$n 2>&1 | head -1
done

echo; echo "#### 4. Konum zinciri (map -> odom -> base_link)"
timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 | head -8
echo "  --- odom -> base_link"
timeout 5 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -6

echo; echo "#### 5. Konular"
timeout 8 ros2 topic list -t 2>&1 | grep -E "map|cmd_vel|plan|odom|cloud|costmap|explore|navigate"
echo; echo "  /rtabmap/map yayın hızı:"; timeout 6 ros2 topic hz /rtabmap/map 2>&1 | tail -2
echo "  /altay/map (sanal duvarlı, Nav2 bunu kullanır) hızı:"; timeout 6 ros2 topic hz /altay/map 2>&1 | tail -2
echo "  ön sonar (/sonar/on) hızı ve son ölçüm:"; timeout 6 ros2 topic hz /sonar/on 2>&1 | tail -2
timeout 4 ros2 topic echo --once /sonar/on 2>&1 | grep -E "range:|frame_id"
echo "  nokta bulutu hızı:"; timeout 6 ros2 topic hz /zed/zed_node/point_cloud/cloud_registered 2>&1 | tail -2
echo "  /cmd_vel (Nav2 hareket komutu) hızı:"; timeout 6 ros2 topic hz /cmd_vel 2>&1 | tail -2
echo "  /cmd_vel kimler yayınlıyor / dinliyor:"; timeout 6 ros2 topic info /cmd_vel 2>&1

echo; echo "#### 6. Eylemler"
timeout 6 ros2 action list 2>&1
echo "  explore_lite kurulu mu: $(ros2 pkg prefix explore_lite 2>&1)"

echo; echo "#### 7. Kayıtlardaki hatalar ve son satırlar"
for f in launcher nav2 rtabmap harita zed govde; do
  echo; echo "---- $f.log (hata / uyarı satırları, son 25)"
  grep -aiE "error|exception|traceback|failed|warn|hata|bulunamad|açılamad" "$LOG/$f.log" 2>/dev/null | tail -25
  echo "---- $f.log (son 15 satır)"
  tail -15 "$LOG/$f.log" 2>/dev/null | tr '\r' '\n' | tail -15
done
echo; echo "---- panel_log.txt (son 50)"
tail -50 "$KLASOR/panel_log.txt" 2>/dev/null
echo; echo "---- nav2_altay.yaml var mı"; ls -la "$KLASOR/nav2_altay.yaml" 2>&1
echo "---- /tmp dosyaları"; cat /tmp/altay_harita_konusu 2>&1; ls -la /tmp/altay_harita_donusum.json 2>&1
echo "---- haritalar"; python3 "$KLASOR/harita_yonetim.py" liste 2>&1
echo "---- aktif harita"; cat "$HOME/altay_haritalar/aktif.json" 2>&1
echo; echo "---- konum durumu"; cat /tmp/altay_konum.json 2>&1
echo; echo "---- RTAB-Map son açılış"; cat /tmp/altay_rtabmap_baslangic 2>&1
} > "$OUT" 2>&1

echo "Bitti: $OUT  (bu dosyayı gönder)"
