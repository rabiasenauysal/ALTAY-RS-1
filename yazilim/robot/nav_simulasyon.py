# -*- coding: utf-8 -*-
"""
ALTAY RS-1  NAVİGASYON SİMÜLASYONU (robot ve ZED gerekmez)

altay_nav.py içindeki haritalama, yol bulma, keşif, serbest dolaşma ve güvenlik kodunu
sanal bir atölyede çalıştırır. Kamera derinliği ışın izleme ile üretilir (yüzde 1 gürültülü),
robot kızaklı sürüş modeliyle hareket eder, bir "insan" atölyede gidip gelir.

  python3 nav_simulasyon.py                  keşif + serbest dolaşma, sonuç: sim_sonuc.png
  python3 nav_simulasyon.py --goster         canlı pencere (opencv)
  python3 nav_simulasyon.py --tohum 3        başka bir rastgele düzen

Ayar denemeleri için altay_nav.py içindeki sabitleri değiştirip burada deneyebilirsin.
"""
import math, time, argparse
import numpy as np
import cv2
import altay_nav as nav

GT_RES = 0.025
CAM_H = 0.28
VMAX = 0.70             # m/s, 255 PWM (107 dev/dk, 125 mm teker)
IZ = 0.50               # m, teker izi
KAYMA = 1.6             # kızaklı sürüşte etkin iz genişliği çarpanı (yerinde dönüş yavaşlar)
FPS = 15
ROBOT_UZUN_ON, ROBOT_UZUN_ARKA, ROBOT_YARIM_EN = 0.21, 0.24, 0.25


class Atolye:
    """Gerçek dünya: her hücrede engel yüksekliği (m), 0 = boş zemin"""
    def __init__(self, tohum):
        rng = np.random.default_rng(tohum)
        self.W, self.H = 10.0, 8.0
        self.ox, self.oy = -2.0, -4.0                       # robot (0,0) noktasında başlar
        nx, ny = int(self.W / GT_RES), int(self.H / GT_RES)
        self.h = np.zeros((ny, nx), np.float32)
        self.kutu(self.ox, self.oy, self.ox + self.W, self.oy + 0.1, 2.0)        # duvarlar
        self.kutu(self.ox, self.oy + self.H - 0.1, self.ox + self.W, self.oy + self.H, 2.0)
        self.kutu(self.ox, self.oy, self.ox + 0.1, self.oy + self.H, 2.0)
        self.kutu(self.ox + self.W - 0.1, self.oy, self.ox + self.W, self.oy + self.H, 2.0)
        self.kutu(3.0, -4.0, 3.15, 0.2, 2.0)                # ara duvar, kapı 1.1 m
        self.kutu(3.0, 1.3, 3.15, 4.0, 2.0)
        self.kutu(-1.9, 2.6, 2.5, 3.9, 0.9)                 # tezgah
        self.kutu(5.0, -1.0, 6.2, -0.3, 0.75)               # sandık
        for i in range(6):                                   # rastgele kutular
            x, y = rng.uniform(-1.5, 7.5), rng.uniform(-3.5, 2.0)
            if math.hypot(x, y) < 1.2 or abs(x - 3.07) < 0.8:
                continue
            w, d = rng.uniform(0.2, 0.5), rng.uniform(0.2, 0.5)
            self.kutu(x, y, x + w, y + d, rng.uniform(0.1, 0.6))
        for (mx, my) in ((0.5, -2.5), (6.5, 2.0)):          # masalar: 4 ayak (ayak arası 0.7 m, tabla 0.75 m)
            for dx in (0, 0.7):
                for dy in (0, 0.7):
                    self.kutu(mx + dx, my + dy, mx + dx + 0.05, my + dy + 0.05, 0.75)
            self.masa_tablasi = getattr(self, 'masa_tablasi', []) + [(mx, my, mx + 0.75, my + 0.75)]
        self.statik = self.h.copy()
        self.insan = np.array([1.5, -1.0]); self.insan_v = np.array([0.0, 0.5])

    def kutu(self, x0, y0, x1, y1, yuk):
        i0, i1 = int((y0 - self.oy) / GT_RES), int(math.ceil((y1 - self.oy) / GT_RES))
        j0, j1 = int((x0 - self.ox) / GT_RES), int(math.ceil((x1 - self.ox) / GT_RES))
        self.h[max(i0, 0):i1, max(j0, 0):j1] = np.maximum(self.h[max(i0, 0):i1, max(j0, 0):j1], yuk)

    def adim(self, dt, robot_xy=None):
        if robot_xy is None or math.hypot(*(self.insan + self.insan_v * 0.8 - robot_xy)) > 0.75:
            self.insan += self.insan_v * dt          # insan robota çarpmadan durur
        if not -2.5 < self.insan[1] < 1.8:
            self.insan_v *= -1
        self.h = self.statik.copy()
        x, y = self.insan
        self.kutu(x - 0.2, y - 0.2, x + 0.2, y + 0.2, 1.7)

    def yukseklik(self, x, y):
        i = ((y - self.oy) / GT_RES).astype(np.int64); j = ((x - self.ox) / GT_RES).astype(np.int64)
        icerde = (i >= 0) & (i < self.h.shape[0]) & (j >= 0) & (j < self.h.shape[1])
        out = np.full(x.shape, 2.0, np.float32)
        out[icerde] = self.h[i[icerde], j[icerde]]
        return out

    def kamera(self, x, y, yaw, rng):
        """Kamera (robot merkezinin 0.13 m önünde) için dünya noktaları"""
        cx, cy = x + nav.MERKEZ_OFSET * math.cos(yaw), y + nav.MERKEZ_OFSET * math.sin(yaw)
        az = np.radians(np.linspace(-55, 55, 120))[None, :]
        el = np.radians(np.linspace(-35, 30, 60))[:, None]
        az, el = np.broadcast_arrays(az, el)
        az, el = az.ravel(), el.ravel()
        s = np.arange(0.05, 3.6, 0.02)[:, None]                         # yatay uzaklık adımları
        z = CAM_H + s * np.tan(el)[None, :]
        px = cx + s * np.cos(yaw + az)[None, :]; py = cy + s * np.sin(yaw + az)[None, :]
        hy = self.yukseklik(px, py)
        vur = (z <= 0) | (hy > z)
        ilk = np.argmax(vur, axis=0); var = vur.any(axis=0)
        k = np.arange(len(az))
        S = s[ilk, 0]
        zemin = z[ilk, k] <= 0
        S = np.where(zemin, CAM_H / np.maximum(-np.tan(el), 1e-6), S)    # zemin kesişimi tam yerinde
        S = S[var]; azv = az[var]; elv = el[var]
        r = S / np.cos(elv) * (1 + rng.normal(0, 0.01, len(S)))
        S = r * np.cos(elv)
        Z = CAM_H + S * np.tan(elv)
        X = cx + S * np.cos(yaw + azv); Y = cy + S * np.sin(yaw + azv)
        return np.stack([X, Y, Z], axis=1), (cx, cy, CAM_H)

    def sonar(self, x, y, yaw, aci, menzil=3.0):
        bx = x + (ROBOT_UZUN_ON if aci == 0 else 0) * math.cos(yaw)
        by = y + (ROBOT_UZUN_ON if aci == 0 else 0) * math.sin(yaw)
        if aci != 0:
            bx += ROBOT_YARIM_EN * math.cos(yaw + aci); by += ROBOT_YARIM_EN * math.sin(yaw + aci)
        d = np.arange(0.02, menzil, 0.01)
        h = self.yukseklik(bx + d * math.cos(yaw + aci), by + d * math.sin(yaw + aci))
        i = np.nonzero(h > 0.03)[0]
        return int(d[i[0]] * 100) if len(i) else -1

    def carpisma(self, x, y, yaw):
        u = np.linspace(-ROBOT_UZUN_ARKA, ROBOT_UZUN_ON, 12); v = np.linspace(-ROBOT_YARIM_EN, ROBOT_YARIM_EN, 12)
        U, V = np.meshgrid(u, v)
        X = x + U * math.cos(yaw) - V * math.sin(yaw); Y = y + U * math.sin(yaw) + V * math.cos(yaw)
        return bool((self.yukseklik(X.ravel(), Y.ravel()) > 0.03).any())


def surus(x, y, yaw, sol, sag, dt):
    def hiz(p):
        return 0.0 if abs(p) < nav_min_pwm else VMAX * p / 255.0
    vl, vr = hiz(sol), hiz(sag)
    v = (vl + vr) / 2; w = (vr - vl) / (IZ * KAYMA)
    return x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt

nav_min_pwm = 70


def m_dogrula(paket):
    """Arduino'daki M ayrıştırıcısının Python karşılığı (paket biçimi testi)"""
    if len(paket) != 12 or paket[0] != 'M' or paket[-1] != '\n':
        return None
    b = paket[1:11]
    if b[0] not in '+-' or b[4] not in '+-' or not (b[1:4] + b[5:8]).isdigit():
        return None
    if int(b[8:10], 16) != sum(map(ord, b[:8])) % 256:
        return None
    return int(b[0:4]), int(b[4:8])


def calistir(tohum=1, goster=False, kesif_sn=600, dolas_sn=240):
    rng = np.random.default_rng(tohum)
    dunya = Atolye(tohum)
    h = nav.Harita(boyut=20.0)
    h.zemin_z = 0.0
    gez = nav.Gezgin(h, tohum=tohum)
    x, y, yaw = 0.0, 0.0, 0.0
    t = 0.0; dt = 1.0 / FPS
    iz = []; carp = 0; carp_kayit = []; olaylar = []; varis = 0; onceki_durum = None
    tele = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': 1, 'fren': 0, 't': 0.0}
    gez.mod_ayarla('KESIF', t)
    asama = 'KESIF'; kesif_bitis = None; plan_sure = []
    onceki_yaw = yaw
    while True:
        dunya.adim(dt, np.array([x, y]))
        pw, kam = dunya.kamera(x, y, yaw, rng)
        cam = np.array(kam)
        donme = math.degrees(abs(nav.aci_fark(yaw, onceki_yaw))) / dt; onceki_yaw = yaw
        if donme < nav.DONME_HIZ_MAX:
            h.guncelle(pw, cam, (x, y))
        p_lvl = (pw - cam) @ nav.rz(-yaw).T
        a = nav.algila(p_lvl, CAM_H)
        on = dunya.sonar(x, y, yaw, 0)
        tele.update(on=on, sol=dunya.sonar(x, y, yaw, math.pi / 2), sag=dunya.sonar(x, y, yaw, -math.pi / 2),
                    fren=int(0 < on < 25), t=t)
        t0 = time.time()
        sol, sag = gez.adim(t, (x, y, yaw), a, tele)
        plan_sure.append(time.time() - t0)
        paket = nav.m_paketi(sol, sag)
        cozum = m_dogrula(paket)
        assert cozum == (max(-255, min(255, int(round(sol)))), max(-255, min(255, int(round(sag))))), (paket, sol, sag)
        sol, sag = cozum
        if tele['fren'] and sol >= 0 and sag >= 0 and sol + sag > 0:      # Arduino ön freni
            sol = sag = 0
        nx, ny, nyaw = surus(x, y, yaw, sol, sag, dt)
        if dunya.carpisma(nx, ny, nyaw):
            carp += 1
            insan = math.hypot(nx - dunya.insan[0], ny - dunya.insan[1]) < 0.7
            carp_kayit.append((round(t, 1), round(x, 2), round(y, 2), round(math.degrees(yaw)), sol, sag, gez.mod, gez.durum, 'insan' if insan else 'sabit', round(a['on'], 2), tele['on']))
        else:
            x, y, yaw = nx, ny, nyaw
        if gez.durum != onceki_durum or gez.mesaj and (not olaylar or olaylar[-1][2] != gez.mesaj):
            olaylar.append((round(t, 1), f"{gez.mod}/{gez.durum}", gez.mesaj)); onceki_durum = gez.durum
        if gez.mod == 'DOLAS' and gez.durum == 'MOLA' and (len(olaylar) < 2 or olaylar[-2][1] != 'DOLAS/MOLA'):
            pass
        iz.append((x, y))
        t += dt
        if asama == 'KESIF' and (gez.mod == 'BEKLE' or t > kesif_sn):
            kesif_bitis = t; asama = 'DOLAS'; gez.mod_ayarla('DOLAS', t); dolas_bas = t
            kesif_iz = len(iz)
        elif asama == 'DOLAS' and t - dolas_bas > dolas_sn:
            break
        if goster:
            img = nav.HaritaCizici().ciz(h, (x, y, yaw), gez)
            cv2.imshow('sim', img)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    varis = sum(1 for o in olaylar if o[1] == 'DOLAS/MOLA')

    # kapsama: gerçekte robotun girebileceği boş zeminin ne kadarı haritada BOŞ olarak biliniyor
    st = dunya.statik
    engel = (st > 0.03).astype(np.uint8)
    uz = cv2.distanceTransform(1 - engel, cv2.DIST_L2, 5) * GT_RES
    girilir = uz >= nav.R_SERT
    n_ok, et = cv2.connectedComponents(girilir.astype(np.uint8))
    i0, j0 = int((0 - dunya.oy) / GT_RES), int((0 - dunya.ox) / GT_RES)
    bolge = et == et[i0, j0]
    ii, jj = np.nonzero(bolge)
    X = dunya.ox + (jj + 0.5) * GT_RES; Y = dunya.oy + (ii + 0.5) * GT_RES
    hi, hj = h.ij(X, Y)
    bilinen_bos = h.L[hi, hj] < nav.BOS_ESIK
    kapsama = float(bilinen_bos.mean())
    # yanlış engel: gerçekte boş (engelden 15 cm uzak) ama haritada dolu
    occ_map = h.L > nav.DOLU_ESIK
    ii2, jj2 = np.nonzero(occ_map)
    gx, gy = h.xy(ii2, jj2)
    gi = ((gy - dunya.oy) / GT_RES).astype(int); gj = ((gx - dunya.ox) / GT_RES).astype(int)
    ok = (gi >= 0) & (gi < st.shape[0]) & (gj >= 0) & (gj < st.shape[1])
    yanlis = int((uz[gi[ok], gj[ok]] > 0.15).sum())
    sonuc = dict(kesif_sn=round(kesif_bitis or 0, 1), kapsama=round(kapsama, 3), carpisma_kare=carp,
                 yanlis_dolu_hucre=yanlis, dolu_hucre=int(occ_map.sum()), dolas_varis=varis,
                 adim_ms_ort=round(1000 * float(np.mean(plan_sure)), 1), adim_ms_max=round(1000 * float(np.max(plan_sure)), 1),
                 yol_m=round(float(np.sum(np.hypot(*np.diff(np.array(iz), axis=0).T))), 1))
    sonuc['carpisma_sabit'] = sum(1 for c in carp_kayit if c[8] == 'sabit')
    calistir.carp_kayit = carp_kayit
    return sonuc, dunya, h, np.array(iz), kesif_iz, olaylar, gez


def resim(dunya, h, iz, kesif_iz, yol):
    st = dunya.statik
    W = 600; olcek = W / dunya.W; H = int(dunya.H * olcek)
    gt = np.full((st.shape[0], st.shape[1], 3), 235, np.uint8)
    gt[st > 0.03] = (40, 40, 40)
    gt[(st > 0.03) & (st < 0.45)] = (60, 60, 200)
    gt = cv2.resize(gt[::-1], (W, H), interpolation=cv2.INTER_NEAREST)
    for (x0, y0, x1, y1) in dunya.masa_tablasi:
        p0 = (int((x0 - dunya.ox) * olcek), int(H - (y1 - dunya.oy) * olcek)); p1 = (int((x1 - dunya.ox) * olcek), int(H - (y0 - dunya.oy) * olcek))
        cv2.rectangle(gt, p0, p1, (0, 140, 255), 1)
    def px(x, y): return int((x - dunya.ox) * olcek), int(H - (y - dunya.oy) * olcek)
    pts = np.array([px(*p) for p in iz], np.int32)
    cv2.polylines(gt, [pts[:kesif_iz]], False, (0, 170, 0), 1)
    cv2.polylines(gt, [pts[kesif_iz:]], False, (255, 120, 0), 1)
    # harita aynı çerçevede
    hm = np.full((H, W, 3), 110, np.uint8)
    ys, xs = np.mgrid[0:H, 0:W]
    X = dunya.ox + (xs + 0.5) / olcek; Y = dunya.oy + (H - ys - 0.5) / olcek
    i, j = h.ij(X, Y); L = h.L[i, j]
    hm[L < nav.BOS_ESIK] = (235, 235, 235); hm[L > nav.DOLU_ESIK] = (20, 20, 20)
    yazi = lambda im, s: cv2.putText(im, s, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    yazi(gt, "gercek atolye + iz (yesil kesif, mavi dolasma)"); yazi(hm, "robotun cikardigi harita")
    out = np.hstack([gt, np.full((H, 8, 3), 255, np.uint8), hm])
    cv2.imwrite(yol, out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--tohum', type=int, default=1)
    ap.add_argument('--goster', action='store_true')
    ap.add_argument('--cikti', default='sim_sonuc.png')
    arg = ap.parse_args()
    sonuc, dunya, h, iz, kesif_iz, olaylar, gez = calistir(arg.tohum, arg.goster)
    for o in olaylar[:400]:
        if o[2]:
            print(o)
    print(sonuc)
    resim(dunya, h, iz, kesif_iz, arg.cikti)
    print("resim:", arg.cikti)
