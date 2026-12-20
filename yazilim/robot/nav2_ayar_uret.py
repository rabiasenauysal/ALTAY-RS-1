# -*- coding: utf-8 -*-
"""
ALTAY RS-1 için Nav2 ayar dosyasını üretir (altay_baslat.sh her açılışta çağırır).

Kurulu Nav2'nin kendi örnek ayar dosyasını (/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml) okur,
robotumuza göre değiştirip nav2_altay.yaml olarak yazar. Böylece eklenti listeleri kurulu sürümle hep uyumlu kalır.

    python3 nav2_ayar_uret.py [harita_konusu] [zemin_z]
        harita_konusu: varsayılan /altay/map (harita_panele.py: RTAB-Map haritası + sanal duvar + yasak alan)
        zemin_z: haritada zeminin (base_link) yüksekliği, metre. Engel yükseklikleri buna göre kaydırılır.
                 (ZED'in odom başlangıcı kameranın yüksekliğinde olduğu için zemin genelde -0.28 civarı çıkar)

Robotla ilgili değerler aşağıdaki AYARLAR bölümünde.
"""
import os
import json
import sys
import yaml

# ---------------- AYARLAR ----------------
KAYNAK = "/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml"
HEDEF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "nav2_altay.yaml")
ODOM = "/zed/zed_node/odom"
NOKTA_BULUTU = "/zed/zed_node/point_cloud/cloud_registered"
ROBOT_YARICAP = 0.31        # m, gövdeyi saran çember (sadece yedek; asıl olarak aşağıdaki dikdörtgen kullanılır)
# Gövde v9: tekerlerle birlikte 484 mm geniş; ön etek merkezden 194 mm önde, arka kapak 177 mm geride. +1 cm pay.
IZ = [[0.205, 0.252], [0.205, -0.252], [-0.187, -0.252], [-0.187, 0.252]]   # m, base_link'e göre (x ileri, y sola)
AYAK_IZI = "[" + ", ".join(f"[{x}, {y}]" for x, y in IZ) + "]"
ZEMIN_SILME_MIN = 0.6       # m, zemin ışınları kameradan bu mesafeden önce engel silmez
ENGEL_MIN = 0.04            # m, yerden bu yükseklikten itibaren engel (ayak demirleri, sandalye ayakları)
                            # zemin yanlışlıkla engel görünürse 0.06 yap
ENGEL_MAX = 0.55            # m, robotun boyu (~40 cm, tepsi kapağı) + 15 cm pay. Bundan yüksekteki şeylerin altından geçebilir
HIZ_ILERI = 0.25            # m/s, otonomda en yüksek ileri hız (tam güç ~0.7 m/s)
HIZ_DONUS = 0.8             # rad/s, yerinde dönüş hızı (hızlı dönüşte kamera görüntüsü bulanıklaşıp konum kayıyor)
SISIRME = 0.70              # m, engel çevresinde pahalı bölge (8 Aralık: 0.60)
GORUS = 3.0                 # m, ZED nokta bulutunun engel haritasına işlendiği en uzak mesafe (RTAB-Map ile aynı)
SONAR_KATMANI = True        # ultrasonikler (camı ve ZED'in göremediği yüzeyleri görür) engel haritasına eklensin
SONAR_KONULARI = ["/sonar/on", "/sonar/sol", "/sonar/sag"]   # surucu_kol.py yayınlar (1 sn tutarlılık süzgecinden geçmiş)
# -----------------------------------------


class TakmaAdsiz(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def main():
    harita = sys.argv[1] if len(sys.argv) > 1 else "/altay/map"
    zemin = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    emin, emax = zemin + ENGEL_MIN, zemin + ENGEL_MAX          # haritadaki gerçek z değerleri
    with open(KAYNAK) as f:
        p = yaml.safe_load(f)

    def rp(dugum):
        return p.setdefault(dugum, {}).setdefault("ros__parameters", {})

    # her yerde gerçek zaman
    for d in p.values():
        if isinstance(d, dict) and isinstance(d.get("ros__parameters"), dict):
            d["ros__parameters"]["use_sim_time"] = False

    bt = rp("bt_navigator")
    bt.update(global_frame="map", robot_base_frame="base_link", odom_topic=ODOM)
    # kendi davranış ağacımız: kurtarmada geri gitme ve 90 derece dönme yok (altay_bt.xml)
    bt["default_nav_to_pose_bt_xml"] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "altay_bt.xml")

    # ---- yol izleme: Regulated Pure Pursuit (kızaklı sürüşte yerinde dönebilir) ----
    cs = rp("controller_server")
    cs["controller_frequency"] = 15.0
    cs["odom_topic"] = ODOM
    cs["progress_checker"] = {"plugin": "nav2_controller::SimpleProgressChecker",
                              "required_movement_radius": 0.2, "movement_time_allowance": 30.0}
    cs["general_goal_checker"] = {"plugin": "nav2_controller::SimpleGoalChecker", "stateful": True,
                                  "xy_goal_tolerance": 0.30, "yaw_goal_tolerance": 3.14}   # 26 Kasım: 0.25
    cs["controller_plugins"] = ["FollowPath"]
    cs["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": HIZ_ILERI,
        # 8 Aralık: 0.5 / 0.35 / 0.9 idi. Uzağa bakınca robot köşeleri kesiyor, koridora masa ayağının
        # dibinden giriyordu. Daha yakına bakınca çizilen yolu daha sıkı izler.
        "lookahead_dist": 0.4, "min_lookahead_dist": 0.3, "max_lookahead_dist": 0.6,
        "lookahead_time": 1.5, "use_velocity_scaled_lookahead_dist": False,
        "rotate_to_heading_angular_vel": HIZ_DONUS,
        "transform_tolerance": 0.5,
        "min_approach_linear_velocity": 0.12, "approach_velocity_scaling_dist": 0.4,   # 8 Aralık: 0.08 / 0.6
        "use_collision_detection": True, "max_allowed_time_to_collision_up_to_carrot": 1.0,
        # 8 Aralık: virajda yavaşlama kapatıldı (True idi). Yüklü robot yavaşlayınca motorlar zorlanıp duruyordu.
        "use_regulated_linear_velocity_scaling": False, "use_cost_regulated_linear_velocity_scaling": False,
        "regulated_linear_scaling_min_radius": 0.9, "regulated_linear_scaling_min_speed": 0.1,
        # 26 Kasım: 0.5 (~30 derece) idi. Yol biraz sağa sola oynadıkça robot sürekli yerinde dönüyordu;
        # artık ~45 derece üstünde yerinde döner, altında dönerek ilerler.
        "use_rotate_to_heading": True, "rotate_to_heading_min_angle": 0.8,
        "max_angular_accel": 2.0, "allow_reversing": False,
        "max_robot_pose_search_dist": 10.0,
    }

    obs = {"topic": NOKTA_BULUTU, "data_type": "PointCloud2", "marking": True, "clearing": True,
           "min_obstacle_height": emin, "max_obstacle_height": emax,
           "obstacle_max_range": GORUS, "obstacle_min_range": 0.0,
           "raytrace_max_range": GORUS + 0.5, "raytrace_min_range": 0.0}
    # 8 Aralık: cost_scaling_factor 4 -> 2. Engelin çevresindeki maliyet daha yavaş azalır, yol bulucu yolu
    # koridorun ortasından çizer (4'te yol duvar uçlarının ve masa ayaklarının dibinden geçiyordu).
    sisir = {"plugin": "nav2_costmap_2d::InflationLayer", "cost_scaling_factor": 2.0, "inflation_radius": SISIRME}
    # ultrasonik katmanı: ayrı katman olduğu için ZED'in ışınları (camdan geçip) bu işaretleri silemez.
    # Ölçüm en uzak mesafedeyse (yankı yok) o koni boşaltılır.
    sonar = {"plugin": "nav2_costmap_2d::RangeSensorLayer", "enabled": True, "topics": SONAR_KONULARI,
             "phi": 1.2, "inflate_cone": 1.0, "no_readings_timeout": 0.0,
             "clear_threshold": 0.2, "mark_threshold": 0.8, "clear_on_max_reading": True,
             "input_sensor_type": "VARIABLE"}
    katman_sonar = ["sonar_layer"] if SONAR_KATMANI else []

    # ---- yerel harita: robotun etrafı 4 x 4 m, ZED nokta bulutundan ----
    lc = p.setdefault("local_costmap", {}).setdefault("local_costmap", {}).setdefault("ros__parameters", {})
    lc.clear()
    lc.update(update_frequency=5.0, publish_frequency=2.0, global_frame="odom", robot_base_frame="base_link",
              use_sim_time=False, rolling_window=True, width=4, height=4, resolution=0.05,
              footprint=AYAK_IZI, transform_tolerance=0.5,
              plugins=["static_layer", "voxel_layer"] + katman_sonar + ["inflation_layer"], always_send_full_costmap=True)
    # 8 Aralık: yerel haritaya da kayıtlı harita (sanal duvar ve yasak alanlarıyla) eklendi. Önceden robotu süren
    # yol izleyici sanal duvarları hiç görmüyordu; virajı keserken duvarın içine girip orada kalıyordu.
    lc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": harita,
                          "map_subscribe_transient_local": False}
    lc["voxel_layer"] = canli = {"plugin": "nav2_costmap_2d::VoxelLayer", "enabled": True, "publish_voxel_map": False,
                         "origin_z": zemin - 0.02, "z_resolution": 0.06, "z_voxels": 16, "max_obstacle_height": emax,
                         "mark_threshold": 0, "observation_sources": "nokta zemin", "nokta": dict(obs),
                         # sadece silme kaynağı: zemine düşen ışınlar aradaki hayalet engelleri siler
                         # (sarsıntıda bir anlık yanlış işaretlenen noktalar orada takılı kalmasın).
                         # 25 Kasım: ilk 0.6 m'de silmez. Robotun dibindeki alçak engel (5 cm'lik masa demiri)
                         # ZED'in göremediği bölgeye girince, üstünden geçen ışınlar onu siliyordu ve robot
                         # demire tekrar tekrar sürtüyordu.
                         "zemin": dict(obs, marking=False, clearing=True, raytrace_min_range=ZEMIN_SILME_MIN,
                                       min_obstacle_height=zemin - 0.30, max_obstacle_height=emax)}
    lc["inflation_layer"] = dict(sisir)
    if SONAR_KATMANI:
        lc["sonar_layer"] = dict(sonar)

    # ---- genel harita: RTAB-Map haritası (sanal duvarlı, /altay/map) + sonar ----
    gc = p.setdefault("global_costmap", {}).setdefault("global_costmap", {}).setdefault("ros__parameters", {})
    gc.clear()
    gc.update(update_frequency=1.0, publish_frequency=1.0, global_frame="map", robot_base_frame="base_link",
              use_sim_time=False, footprint=AYAK_IZI, resolution=0.05, track_unknown_space=True,
              transform_tolerance=0.5, plugins=["static_layer", "voxel_layer"] + katman_sonar + ["inflation_layer"],
              always_send_full_costmap=True)
    gc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": harita,
                          "map_subscribe_transient_local": False}
    # 25 Kasım: kayıtlı harita (static_layer) sabit, sensörler onu silemez. Üstüne CANLI engel katmanı eklendi:
    # ZED'in şu an gördüğü yeni engeller (haritada açık yere konmuş sandalye) yol bulucuya da girer, robot
    # etrafından yol çizer. Bu katman kayıtlı haritaya yazılmaz; engel kalkınca ZED'in ışınları siler.
    # İki katman üst üste konur: kayıtlı haritada YA DA şu an engel olan yere girilmez.
    # Sonar burada da var: cam gibi ZED'in göremediği engellerde yol bulucu da etrafından dolaşsın.
    gc["voxel_layer"] = json.loads(json.dumps(canli))
    # 26 Kasım: genel haritada canlı engeller daha sakin olsun (yol her saniye sağdan soldan çizilip robot
    # dönüp durmasın): ZED'in son 1 sn'lik gözlemleri birlikte tutulur, sadece 2.5 m'ye kadar işlenir.
    gc["voxel_layer"]["nokta"].update(observation_persistence=1.0, obstacle_max_range=2.5)
    gc["inflation_layer"] = dict(sisir)
    if SONAR_KATMANI:
        gc["sonar_layer"] = dict(sonar)

    pl = rp("planner_server")
    pl["planner_plugins"] = ["GridBased"]
    # tolerance 0.2 (önce 0.5): hedef engelin içine düşerse robot 50 cm'ye kadar sıkışarak yaklaşmaya
    # çalışıyordu (25 Kasım, örtülü masa); şimdi "ulaşılamaz" der, keşif başka hedef seçer.
    pl["GridBased"] = {"plugin": "nav2_navfn_planner/NavfnPlanner", "tolerance": 0.2,
                       "use_astar": True, "allow_unknown": True}

    bs = rp("behavior_server")
    bs.update(global_frame="odom", robot_base_frame="base_link", transform_tolerance=0.5)

    vs = rp("velocity_smoother")
    vs.update(smoothing_frequency=20.0, scale_velocities=False, feedback="OPEN_LOOP",
              max_velocity=[HIZ_ILERI + 0.05, 0.0, HIZ_DONUS + 0.2], min_velocity=[-0.15, 0.0, -(HIZ_DONUS + 0.2)],
              max_accel=[0.8, 0.0, 2.5], max_decel=[-1.0, 0.0, -3.0], odom_topic=ODOM,
              deadband_velocity=[0.0, 0.0, 0.0], velocity_timeout=1.0)

    # haritayı RTAB-Map veriyor, AMCL ve map_server kullanılmıyor
    for gereksiz in ("amcl", "map_server", "map_saver"):
        p.pop(gereksiz, None)

    with open(HEDEF, "w") as f:
        # Takma ad (&id001 / *id001) yazılmasın: ROS'un ayar okuyucusu desteklemiyor ve Nav2 hiç açılmıyor
        # (17 Kasım: sonar katmanının konu listesi iki yerde aynı liste olduğu için yazılmıştı).
        yaml.dump(p, f, Dumper=TakmaAdsiz, sort_keys=False, allow_unicode=True)
    print(f"Nav2 ayarı yazıldı: {HEDEF}  (harita konusu {harita}, zemin z={zemin:.3f}, engel z {emin:.3f} .. {emax:.3f})")


if __name__ == "__main__":
    main()
