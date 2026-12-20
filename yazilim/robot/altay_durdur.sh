#!/bin/bash
# ALTAY RS-1: altay_baslat.sh ile açılan her şeyi kapatır.
# Önce robot durur (sürücü), sonra RTAB-Map düzgünce kapatılır ki harita veritabanına yazılsın, sonra geri kalanlar.
touch /tmp/altay_rtabmap_dur /tmp/altay_kaldirim_dur   # RTAB-Map ve kaldırım döngüleri yeniden açmasın
pkill -TERM -f "surucu_kol.py" 2>/dev/null
pkill -TERM -f "surucu_kol_launcher.py" 2>/dev/null

echo "Harita kaydediliyor (RTAB-Map kapanıyor, en fazla 45 sn)..."
# SIGTERM: programlar arka planda başlatıldığı için SIGINT'i (Ctrl+C) yok sayıyorlar
pkill -TERM -f "launch rtabmap_launch" 2>/dev/null
sleep 1
pkill -TERM -f "rtabmap_slam/rtabmap" 2>/dev/null      # düğümün kendisine de (launch iletmezse)
for i in $(seq 1 45); do
  pgrep -f "rtabmap_slam/rtabmap" >/dev/null || break
  sleep 1
done
if pgrep -f "rtabmap_slam/rtabmap" >/dev/null; then
  echo "  UYARI: RTAB-Map 45 sn'de kapanmadı, zorla kapatılıyor (son birkaç dakika kaybolabilir)"
else
  echo "  Harita kaydedildi."
fi

LISTE="explore_lite harita_panele.py navigation_launch.py controller_server planner_server bt_navigator behavior_server \
smoother_server waypoint_follower velocity_smoother lifecycle_manager rtabmap static_transform_publisher \
zed_camera.launch.py component_container_isolated robot_state_publisher surucu_kol.py surucu_kol_launcher.py web_panel.py \
kaldirim_algila.py telegram_kilit.py"
for p in $LISTE; do pkill -TERM -f "$p" 2>/dev/null; done
sleep 4
for p in $LISTE; do pkill -KILL -f "$p" 2>/dev/null; done
rm -f /tmp/altay_rtabmap_dur /tmp/altay_rtabmap_yeniden /tmp/altay_kaldirim_dur
echo "Hepsi kapatıldı."
