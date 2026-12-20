#!/bin/bash
# ALTAY RS-1: her şeyi tek komutla başlatır (ROS modu).
# Laptop masadayken çalıştır, sonra kapağı kapatıp robota koy, aküyü aç, kumandada ÜÇGEN'e bas.
#   ./altay_baslat.sh        başlat (bina içi: RTAB-Map haritası + Nav2)
#   ./altay_baslat.sh dis    dış mekan: GPS + ZED + kaldırım algılama (RTAB-Map ve Nav2 açılmaz)
#   ./altay_durdur.sh        hepsini kapat
# Kayıtlar: ~/altay_loglar/  (bir şey çalışmazsa oradaki dosyalara bak)

KLASOR="$(cd "$(dirname "$0")" && pwd)"
LOG="$HOME/altay_loglar"
mkdir -p "$LOG"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
export ALTAY_ROS=1
# ROS programları birbirleriyle sadece bilgisayarın içinden konuşsun: Wi-Fi değişince ya da kopunca
# (telefon hotspot'una geçmek gibi) aralarındaki bağlantı kopmasın (17 Kasım: ağ değişince harita ve hareket durdu).
# Elle ros2 komutu çalıştırırken aynı terminalde önce:  export ROS_LOCALHOST_ONLY=1
export ROS_LOCALHOST_ONLY=1

# Robot ölçüleri (kamera kök çerçeve, base_link onun çocuğu). Ölçüler gelince düzeltilecek.
# Gövde v9 modelinden: ZED'in ortası aks ortasının 103 mm önünde, gövde tabanının 254 mm üstünde;
# 125 mm tekerle zemin tabanın 48 mm altında, yani ZED'in ortası yerden ~302 mm.
GOVDE_X=-0.103     # robot merkezi (aks ortası) kameranın kaç m gerisinde (eksi)
GOVDE_Z=-0.302     # zemin kameranın kaç m altında (eksi)

if pgrep -f "zed_camera.launch.py" >/dev/null; then
  echo "Zaten çalışıyor. Önce ./altay_durdur.sh"; exit 1
fi

bas() {   # bas <ad> <komut...>  : arka planda, terminal kapansa da çalışır
  local ad="$1"; shift
  echo "== $(date '+%F %T') ==" >> "$LOG/$ad.log"
  setsid nohup "$@" >> "$LOG/$ad.log" 2>&1 < /dev/null &
  echo "  $ad başladı (kayıt: $LOG/$ad.log)"
}

DIS=0
[ "$1" = "dis" ] && DIS=1
echo "ALTAY RS-1 başlatılıyor$([ $DIS = 1 ] && echo ' (DIŞ MEKAN)')..."
cd "$KLASOR"
rm -f /tmp/altay_rtabmap_dur /tmp/altay_rtabmap_yeniden /tmp/altay_kaldirim_dur

if [ $DIS = 1 ]; then
  # 18 Aralık: dış mekan. GPS (CP2102) surucu_kol.py içinden okunur; kaldırım algılama ayrı programda.
  python3 -c "import serial" 2>/dev/null || echo "  UYARI: pyserial yok:  pip3 install pyserial"
  python3 -c "import torch, transformers" 2>/dev/null || echo "  UYARI: torch / transformers yok:  pip3 install torch transformers"
  bas panel     python3 web_panel.py
  bas launcher  python3 surucu_kol_launcher.py
  bas telegram  python3 telegram_kilit.py
  bas zed       ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2 publish_map_tf:=false \
                  param_overrides:="pos_tracking.area_memory:=false;pos_tracking.two_d_mode:=true;pos_tracking.fixed_z_value:=0.0"
  echo "  ZED açılıyor, 12 sn robota dokunma..."
  sleep 12
  bas govde     ros2 run tf2_ros static_transform_publisher --x $GOVDE_X --y 0 --z $GOVDE_Z \
                  --frame-id zed_camera_link --child-frame-id base_link
  # kaldırım modeli kapanırsa yeniden açılır
  bas kaldirim  bash -c 'while [ ! -f /tmp/altay_kaldirim_dur ]; do python3 kaldirim_algila.py; sleep 3; done'
  IP=$(hostname -I | tr ' ' '\n' | grep -v -E '^(172\.17\.|127\.)' | grep -v ':' | head -1)
  echo
  echo "Hazır (DIŞ MEKAN). Telefondan: http://$IP:8000   (laptop telefonun hotspot'una bağlı olmalı)"
  echo "Panelde DIŞ MEKAN kartı: GPS yeşil olunca (açık havada 1 ile 5 dk) yer koy / yol çiz / sürerek kaydet, sonra GİT."
  echo "Kumandada ÜÇGEN = sürücü. Kapatmak için: ./altay_durdur.sh"
  exit 0
fi
# Harita: hiç yoksa yeni harita; varsa en son kullanılan harita "sadece konum" kipinde açılır.
# Panelden başka harita seçilebilir, yeni harita açılabilir; KEŞİF basılınca harita kendiliğinden genişletme kipine geçer.
echo "  Harita: $(python3 harita_yonetim.py baslangic)"
bas panel     python3 web_panel.py
bas launcher  python3 surucu_kol_launcher.py
bas telegram  python3 telegram_kilit.py         # Telegram ile kilit açma (ayar yoksa bekler)
# ZED kendi döngü kapatmasında odom'u sıçratmasın (haritadaki "geri kayma"), döngü kapatmayı RTAB-Map yapıyor.
# two_d_mode: robot düz zeminde gidiyor; ZED'in konumunda yükseklik sabit (0), yatış ve eğim sıfır tutulur.
# Sebep (4 Kasım): ZED'in yükseklik tahmini zamanla 40 cm'ye kadar kaydı, Nav2 zemini engel sanıp
# "collision ahead" diyerek robotu önü boşken durdurdu ve engel haritası kendini temizleyemedi.
bas zed       ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2 publish_map_tf:=false \
                param_overrides:="pos_tracking.reset_odom_with_loop_closure:=false;pos_tracking.area_memory:=false;pos_tracking.two_d_mode:=true;pos_tracking.fixed_z_value:=0.0"
echo "  ZED açılıyor, 12 sn robota dokunma..."
sleep 12
bas govde     ros2 run tf2_ros static_transform_publisher --x $GOVDE_X --y 0 --z $GOVDE_Z \
                --frame-id zed_camera_link --child-frame-id base_link
bas rtabmap   bash "$KLASOR/rtabmap_calistir.sh"      # çökerse kendiliğinden yeniden başlar
sleep 3
# harita_panele.py: panele harita + Nav2'ye duvarlı / yasak alanlı harita (/altay/map). Kapanırsa yeniden açılır.
bas harita    bash -c 'while [ ! -f /tmp/altay_rtabmap_dur ]; do python3 harita_panele.py; sleep 2; done'

# RTAB-Map'in haritasını gerçekten yayınladığı konuyu bul (konu listede olup boş olabilir, mesaj gelene bakılır)
echo "  RTAB-Map haritası bekleniyor..."
HARITA=""
for i in $(seq 1 3); do
  for k in /rtabmap/map /map; do
    if timeout 8 ros2 topic echo --once "$k" nav_msgs/msg/OccupancyGrid >/dev/null 2>&1; then HARITA=$k; break 2; fi
  done
done
[ -z "$HARITA" ] && HARITA=/rtabmap/map && echo "  UYARI: haritadan mesaj gelmedi, /rtabmap/map varsayıldı"
echo "$HARITA" > /tmp/altay_harita_konusu
echo "  Harita konusu: $HARITA"

# Zeminin haritadaki yüksekliği (ZED'in başlangıç noktası kamera hizasında; engel yükseklikleri buna göre kaydırılır)
ZEMIN=$(timeout 20 python3 - <<'PY' 2>/dev/null
import time, rclpy, tf2_ros
rclpy.init(); n = rclpy.create_node('zemin_olc'); b = tf2_ros.Buffer(); tf2_ros.TransformListener(b, n)
t0 = time.time()
while time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.1)
    try:
        t = b.lookup_transform('odom', 'base_link', rclpy.time.Time())
        print(round(t.transform.translation.z, 3)); break
    except Exception:
        pass
PY
)
[ -z "$ZEMIN" ] && ZEMIN=$GOVDE_Z && echo "  UYARI: zemin ölçülemedi, $GOVDE_Z alındı"
echo "  Zemin yüksekliği (haritada): $ZEMIN m"
# Nav2 RTAB-Map haritasını değil, harita_panele.py'nin sanal duvar ve yasak alan eklediği /altay/map'i kullanır
python3 "$KLASOR/nav2_ayar_uret.py" /altay/map "$ZEMIN" >> "$LOG/nav2.log" 2>&1
bas nav2      ros2 launch nav2_bringup navigation_launch.py params_file:="$KLASOR/nav2_altay.yaml" use_sim_time:=false autostart:=true

# Docker (172.17.x) ve IPv6 adresleri atlanır; Wi-Fi adresi yazılsın (24 Kasım: 172.17.0.1 yazdı)
IP=$(hostname -I | tr ' ' '\n' | grep -v -E '^(172\.17\.|127\.)' | grep -v ':' | head -1)
echo
echo "Hazır. Telefondan: http://$IP:8000"
echo "Sesli komut için (garson): https://$IP:8443  (ilk seferde \"Gelişmiş > devam et\")"
echo "Şimdi: kapağı kapat, laptopu robota koy, aküyü aç, kumandada ÜÇGEN (sürücü)."
echo "Sürücü açıldıktan sonra: ÜÇGEN = keşif (harita kendisi çıkar), DAİRE = dur, panelde haritaya dokun = oraya git."
echo "Kapatmak için: ./altay_durdur.sh"
