# Dış mekan benzetimi: gerçek kaldırım L şeklinde; panelde çizilen yol 3 m kaymış (uydu görüntüsü hatası);
# GPS 2 m'lik yavaş değişen hatalı; ZED odometrisi bilinmeyen açıyla dönmüş ve %1 kayıyor.
import math, os, random, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ['HOME'] = '/tmp/testhome_sim'
import dis_veri as dv
import dis_mekan as dm
CIZIM_YOLU = '/home/claude/dis/test/benzetim.png'

def kos(tohum, cizim_kayma=3.0, gps_sigma=2.0, engel=True, odom_teta=1.2, ciz=False):
    random.seed(tohum)
    # gerçek kaldırım orta çizgisi (ENU, m): doğuya 80 m, sonra kuzeye 60 m. Genişlik 2.5 m
    gercek = [(0, 0), (80, 0), (80, 60)]
    ref = (39.8200, 34.8000)
    # çizilen yol: kuzeye 3 m kaymış, köşesi de kaymış
    cizilen = [(0, cizim_kayma), (80 + cizim_kayma, cizim_kayma), (80 + cizim_kayma, 60)]
    veri = {'yerler': [], 'yollar': [{'id': 1, 'ad': 'k', 'kaynak': 'cizim',
                                      'noktalar': [list(dv.latlon(x, y, ref)) for x, y in cizilen]}]}
    hedef_xy = (80, 62)
    # robot gerçek durumu
    x, y, yaw = 2.0, 0.4, math.radians(4)
    T = (odom_teta, 5.0, -3.0)                 # dünya -> odom dönüşümü (bilinmiyor)
    drift = 0.01
    gnx = gny = 0.0
    loglar = []
    b = dm.KonumBirlestir()
    s = dm.Surucu(lambda m, s_='bilgi': loglar.append(m))
    t = 0.0; dt = 0.1
    s_odom = 0.0
    ox = oy = oyaw = None
    en_cok_sapma = 0.0
    yol = []
    basladi = False
    engel_var = False
    def yanal_gercek(px, py):
        en = (1e9, 0)
        for (ax, ay), (bx, by) in zip(gercek, gercek[1:]):
            dx, dy = bx - ax, by - ay; L2 = dx*dx+dy*dy
            u = max(0, min(1, ((px-ax)*dx+(py-ay)*dy)/L2))
            qx, qy = ax+u*dx, ay+u*dy
            d = math.hypot(px-qx, py-qy)
            if d < en[0]:
                yon = math.atan2(dy, dx)
                # sol + : robotun sağında/solunda
                capraz = dx*(py-ay) - dy*(px-ax)
                en = (d, yon, math.copysign(d, capraz))
        return en
    for adim in range(int(900 / dt)):
        t += dt
        # odometri (dünyadan odom çerçevesine, kayma ile)
        c, sn = math.cos(T[0]), math.sin(T[0])
        ox_ = c*x - sn*y + T[1]; oy_ = sn*x + c*y + T[2]
        b.odom_ekle(t, ox_ * (1 + drift), oy_ * (1 + drift), yaw + T[0])
        # GPS 5 Hz, yavaş değişen hata
        if adim % 2 == 0:
            gnx = 0.98*gnx + random.gauss(0, gps_sigma*0.2); gny = 0.98*gny + random.gauss(0, gps_sigma*0.2)
            lat, lon = dv.latlon(x + gnx, y + gny, ref)
            b.gps_ekle(t, lat, lon, 1.2)
        # kaldırım ölçümü (robota göre)
        d, yon, isaretli = yanal_gercek(x, y)
        kd = {'t': t, 'kayma': -isaretli + random.gauss(0, 0.08), 'aci': dm.aci_farki(yon, yaw) + random.gauss(0, 0.03),
              'guven': 0.8, 'engel_m': None, 'sol_bos_m': None, 'sag_bos_m': None}
        if abs(isaretli) > 5.0:
            kd['guven'] = 0.0; kd['kayma'] = None
        # 40. metrede 25 sn duran engel (insan)
        if engel and 38 < x < 41 and y < 2 and 100 < t < 125:
            kd['engel_m'] = max(0.3, 41 - x); kd['sag_bos_m'] = 0.6; engel_var = True
        if not basladi and t > 1.0:
            rota, uz, not_ = dv.rota_bul(b.konum_latlon(), dv.latlon(*hedef_xy, ref), veri)
            s.basla([dv.enu(a, bb, b.ref) for a, bb in rota], rota, 'D blok', b)
            basladi = True
        v, w = s.tick(t, b, kd, False, True) if basladi else (0, 0)
        if basladi and not s.gidiyor:
            break
        # gerçek hareket (biraz kayma)
        x += v*math.cos(yaw)*dt; y += v*math.sin(yaw)*dt; yaw += w*dt*0.95
        yol.append((x, y))
        if s.asama == 'GIT':
            en_cok_sapma = max(en_cok_sapma, yanal_gercek(x, y)[0])
    son = math.hypot(x - hedef_xy[0], y - hedef_xy[1])
    if ciz:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        plt.rcParams['font.family'] = 'Liberation Serif'; plt.rcParams['font.size'] = 12
        fig, ax = plt.subplots(figsize=(7.5, 5.6))
        ax.plot(*zip(*gercek), color='#7cb342', lw=22, alpha=.35, solid_capstyle='butt', label='Gerçek yol kenarı şeridi (2,5 m)')
        ax.plot(*zip(*cizilen), 'b--', lw=1.6, label='Haritada çizilen yol (3 m kaydırılmış)')
        ax.plot(*zip(*yol), 'r-', lw=1.6, label='Robotun izlediği yol')
        ax.plot(*yol[0], 'ko', ms=7, label='Başlangıç')
        ax.plot(*hedef_xy, 'k*', ms=15, label='Hedef')
        ax.plot([39.5, 39.5], [-1.2, 1.2], color='k', lw=4)
        ax.annotate('25 sn duran engel', (39.5, -1.3), (30, -9), fontsize=11, arrowprops=dict(arrowstyle='->'))
        ax.set_xlabel('Doğu (m)'); ax.set_ylabel('Kuzey (m)'); ax.set_aspect('equal'); ax.set_ylim(-12, 66)
        ax.grid(alpha=.3); ax.legend(fontsize=10, loc='upper left')
        fig.tight_layout(); fig.savefig(CIZIM_YOLU, dpi=200)
    return s.asama, round(t, 1), round(son, 2), round(en_cok_sapma, 2), b.rms, [l for l in loglar][:12]

if __name__ == '__main__':
    print(kos(1, ciz=True))
    for tohum in range(2, 8):
        r = kos(tohum, odom_teta=random.uniform(-3, 3))
        print(r[:5])
