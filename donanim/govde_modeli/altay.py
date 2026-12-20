# -*- coding: utf-8 -*-
"""
ALTAY RS-1  -  Teslimat ve servis robotu gövdesi, sürüm 2 (garson konsepti)
Parametrik CadQuery modeli.
Koordinatlar (mm): X sağa, Y arkaya (ön yüz Y=0), Z yukarı. Sunta üst yüzü Z=0.
"""
import cadquery as cq
import os, json, math, itertools

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'altay_stl')
os.makedirs(OUT, exist_ok=True)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
NAME = 'ALTAY RS-1'

# ================================ PARAMETRELER ================================
BX, BY = 400.0, 340.0     # taban suntası 400 (X, genişlik) x 340 (Y, derinlik); bütün katlar aynı ölçü, üst üste
OV = 0.0                  # güverte, laptop katı ve omuz her iki yanda tabandan bu kadar taşar (laptop 354 mm)
UX0, UX1 = -OV, BX + OV    # üst katların X aralığı: -30..370 (400 mm)
RU = 12.0                 # üst plakaların ve laptop katı duvarlarının köşe yarıçapı
BASE_T = 6.0                  # sunta 6 mm (köşelerde motor tutucularla 13 mm)
T = 3.0                   # duvar
RC = 30.0                 # dış köşe yarıçapı (koyu gövde); köşe motoruna çarpmaması için 30
MAXP = 300.0

LOW = 112.0               # alt kat yüksekliği
DECK_Z, DECK_T = LOW, 6.0                     # güverte 112..118
L2_Z = DECK_Z + DECK_T                        # 118
L2_H = 44.0                                   # laptop katı 118..162 (ROG Strix G15 G513IC: 354 x 259 x 20.6..27.2)
SH_Z = L2_Z + L2_H                            # 152
SH_T = 6.0                                    # omuz plakası 152..158
C_Z = SH_Z + SH_T                             # 158 kargo tabanı
C_W, C_D, C_H = 296.0, 264.0, 150.0
C_X0, C_Y0 = BX / 2 - C_W / 2, BY / 2 - C_D / 2             # kutu öne yakın: kablolar laptopun önündeki bölgeye iner
C_TOP = C_Z + C_H                             # 308
C_R = 40.0
HX = [C_X0 + 60, C_X0 + C_W - 60]             # menteşe X
HY, HZ = C_Y0 + C_D + 6, C_TOP + 5            # menteşe ekseni (350, 313)
LID_T, RIM_H, RIM_W = 6.0, 15.0, 8.0
LID_X0, LID_Y0 = C_X0 - 1, C_Y0 - 1
LID_W, LID_D = C_W + 2, C_D + 1
LID_STOP_Y1 = C_Y0 + C_D + 15.0               # menteşe dişlerinin arka sınırı

# Ön yüz bölmesi (ZED + solenoid + reed)
FC_Y0, FC_Y1 = C_Y0 + T, C_Y0 + T + 50        # 63..113
PART_Y0 = FC_Y1                               # ayırıcı panel 113..116
ZED_L, ZED_D, ZED_H = 175.0, 30.0, 33.0
ZED_C = (BX / 2, FC_Y0 + 11 + ZED_D / 2, C_Z + 86.0)     # önünde mandal payı
ZED_TILT = 0.0
# Solenoid (Adafruit 1512 tipi): 53.57 (X) x 41.85 (Y) x 27.59 (Z), dil 13.9 mm dışarı, dil kesiti ~10 x 14 (varsayım)
SOL_L, SOL_W, SOL_H, SOL_OUT = 53.6, 41.9, 27.6, 13.9   # teknik çizim: gövde 24 genişlik, kulaklarla 42, yükseklik 28
SOL_BODY_W = 24.0
SOL_HOLES = [(10.0, -7.0), (10.0, 7.0), (30.0, -7.0), (30.0, 7.0)]   # alt yüz M3 dişli delikler (arka uçtan X, merkezden Y)
SOL_X0 = C_X0 + 196.0
SOL_Y = C_Y0 + 28.0
SOL_Z0 = C_Z + 116.0
SLUG_W, SLUG_H = 10.0, 10.0                    # dil 10 x 10, alt yüzü tabandan 8 mm yukarıda, eğim üstte
SLUG_Z = SOL_Z0 + 8.0 + SLUG_H / 2             # 287
TONGUE_X0 = SOL_X0 + SOL_L + 8.0              # 329.6: dil ucu 5.9 mm girer, kilidin açılması için >= 6.4 mm strok yeter
TONGUE_T = 5.0
# Reed (manyetik kapı sensörü) gövdesi ~28 x 14 x 10
REED = (C_X0 + 50.0, C_Y0 + 8.0, C_Z + 127.0, 28.0, 14.0, 10.0)
# Motor bölgeleri (köşe kaputları)
HOOD_X, HOOD_Y = 95.0, 75.0
HOLD_X, HOLD_Y, HOLD_T = 70.0, 60.0, 7.0          # köşedeki motor tutucu: içe 70, dışa bakan yüz 60, suntadan 7 mm yüksek
MOTOR_AX_Y = [35.0, BY - 35.0]
MOTOR_AX_Z = 25.0
# JGB37-520 redüktörlü motor (çizimden): gövde Ø37, ön yüzde Ø12 x 6 göbek, mil Ø6 göbekten 15.5 çıkar, mil merkezden 7 kaçık
MOT_D, MOT_BOSS_D, MOT_BOSS_L, MOT_SHAFT_L, MOT_ECC = 37.0, 12.0, 6.0, 15.5, 7.0
MOT_L = 22.3                                   # redüktör boyu (toplam 45 mm ölçüsünden)
MOT_Y = 42.8                                   # motor ekseni köşeden bu kadar içeride: basılmış kaputun bacakları arasındaki 40 mm açıklığın ortası
MOT_CZ = 21.5                                  # redüktör merkezi yüksekliği; mil aşağıda: mil ekseni 14.5
MOT_FACE_X = 3.0                               # motor ön yüzü taban kenarından 3 mm içeride
# Elektronik ve akü bölmeleri (v1 ile aynı yerleşim)
EB_X0, EB_Y0, EB_W, EB_D = 20.0, 120.0, 260.0, 180.0
TRAY_L, TRAY_W, TRAY_H = 157.0, 71.0, 30.0
AB_X0, AB_Y0 = 318.0, 138.0
AB_W, AB_D = TRAY_W + 4 + 2 * T, TRAY_L + 4 + 2 * T
# Laptop katı
LAP = (356.0, 262.0, 27.5)                    # ASUS ROG Strix G15 G513IC + pay
LAP_FOOT = 6.0                                # laptop ayağı: altından hava alsın
RAIL_XL, RAIL_XR = BX / 2 - LAP[0] / 2 - 10, BX / 2 + LAP[0] / 2 + 5   # ray sol yüzleri (kalınlık 5), laptopla 5 mm boşluk
STOP_Y = 30.0                                 # laptop ön durdurucu; önünde kablo bölgesi, arkada port boşluğu
RAIL_Y0, RAIL_Y1 = STOP_Y, BY - 6.0
HATCH_Y = BY - T                               # arka kapak 437..440
MAG_Z = SH_Z - 6.0
LATCH_Z = SH_Z - 19.0                         # arka kapak mandalı ekseni
HATCH_MAG_X = [RAIL_XL + 5.3 + 15, BX / 2 - 0.3 - 30, BX / 2 + 0.3 + 30, RAIL_XR - 0.3 - 15]
# Kablo geçişleri
CABLE_SLOT = (C_X0 + 60.0, C_Y0 + T, 21.0, 10.0)     # kargo ön bölme tabanı ve omuz: X 138..159, Y 63..73 (durdurucu cıvatasından ve ZED kaidesinden uzak)
DECK_CABLE = (BX / 2, 17.0, 24.0)              # güverte: solenoid, reed ve Nano USB kabloları alt kata
GPS_W, GPS_D = 44.0, 56.0                      # kubbe kutunun sağındaki 52 mm şeride sığar
GPS_C = (BX - 26.0, BY - 50.0)
GPS_HOLE = (BX - 32.0, BY - 36.0, 14.0)       # kablo deliği laptopun arkasındaki bölgeye iner
SW_D, SW_Z = 21.0, 96.0                       # anahtar deliği: dört alt panelde de, alt kenarı 85.5 mm
SW_HOLE = [(BX / 2,), (BX / 2,)]                # dört panelin de ortasında
# Vidalar
M3, M3T, M4, WOOD = 3.4, 2.8, 4.4, 4.2
NUT_AF, NUT_H = 5.8, 2.6
CSK_D = 6.6

# ================================ YARDIMCILAR ================================
def box(x0, y0, z0, w, d, h):
    return cq.Workplane('XY').box(w, d, h, centered=False).translate((x0, y0, z0))

def cyl_x(x0, y, z, L, d):
    return cq.Workplane('YZ').circle(d / 2).extrude(L).translate((x0, y, z))

def cyl_y(x, y0, z, L, d):
    return cq.Workplane('XZ').circle(d / 2).extrude(-L).translate((x, y0, z))

def cyl_z(x, y, z0, L, d):
    return cq.Workplane('XY').circle(d / 2).extrude(L).translate((x, y, z0))

def hex_z(x, y, z0, h, af=NUT_AF):
    return cq.Workplane('XY').polygon(6, af / math.cos(math.pi / 6)).extrude(h).translate((x, y, z0))

def hex_x(x0, y, z, h, af=NUT_AF):
    return cq.Workplane('YZ').polygon(6, af / math.cos(math.pi / 6)).extrude(h).translate((x0, y, z))

def hex_y(x, y0, z, h, af=NUT_AF):
    return cq.Workplane('XZ').polygon(6, af / math.cos(math.pi / 6)).extrude(-h).translate((x, y0, z))

def csk_z(x, y, ztop, L):
    """Üstten havşa başlı M3: gövde deliği + koni"""
    s = cyl_z(x, y, ztop - L, L + 1, M3)
    s = s.union(cq.Workplane('XY').circle(M3 / 2).workplane(offset=1.8).circle(CSK_D / 2).loft().translate((x, y, ztop - 1.8)))
    return s

def csk_x(xface, y, z, direction):
    """Yan yüzden havşa: xface dış yüz, direction -1 ise dış yüz -X tarafında"""
    cone = cq.Workplane('YZ').circle(CSK_D / 2).workplane(offset=1.8).circle(M3 / 2).loft()
    if direction < 0:
        return cone.translate((xface, y, z))
    return cone.mirror('YZ').translate((xface, y, z))

BASE_SCREWS = []

def wood_z(x, y, ztop, L):
    """3.5 havşa başlı sunta vidası: Ø4.2 geçiş + üstte havşa"""
    if abs(ztop - 4) < 0.01 and (x, y) not in BASE_SCREWS: BASE_SCREWS.append((x, y))     # tabana giren vidalar (şablon için)
    s = cyl_z(x, y, ztop - L - 1, L + 2, WOOD)
    return s.union(cq.Workplane('XY').circle(WOOD / 2).workplane(offset=1.7).circle(7.6 / 2).loft().translate((x, y, ztop - 1.7)))

def wood_up(x, y, zbot, L):
    """Alttan takılan havşa başlı sunta vidası (baş aşağıda)"""
    s = cyl_z(x, y, zbot - 1, L + 2, WOOD)
    return s.union(cq.Workplane('XY').circle(7.6 / 2).workplane(offset=1.7).circle(WOOD / 2).loft().translate((x, y, zbot)))

def side_nut(x, y, z, direction, L=20):
    """Yandan kayan somun yuvası. direction: '+x', '-x', '+y', '-y'. z: somun alt yüzü"""
    h = NUT_H + 0.3
    s = hex_z(x, y, z, h, NUT_AF + 0.2)
    a = NUT_AF + 0.2
    if direction == '+x': s = s.union(box(x, y - a / 2, z, L, a, h))
    if direction == '-x': s = s.union(box(x - L, y - a / 2, z, L, a, h))
    if direction == '+y': s = s.union(box(x - a / 2, y, z, a, L, h))
    if direction == '-y': s = s.union(box(x - a / 2, y - L, z, a, L, h))
    return s

def rrect(x0, y0, w, d, r, corners='all'):
    """Köşeleri yuvarlatılmış dikdörtgen tel çerçeve (2D Workplane)"""
    return cq.Workplane('XY').rect(w, d, centered=False).translate((x0, y0, 0))

def rbox(x0, y0, z0, w, d, h, r, corners=None):
    """Belirli dikey kenarları yuvarlatılmış kutu. corners: [(x,y)] köşe noktaları"""
    s = box(x0, y0, z0, w, d, h)
    if r <= 0:
        return s
    if corners is None:
        return s.edges('|Z').fillet(r)
    for (cx, cy) in corners:
        s = s.edges('|Z').edges(cq.selectors.NearestToPointSelector((cx, cy, z0 + h / 2))).fillet(r)
    return s

def text_on(face, x, y, z, txt, size, depth, ang=0):
    """face: '-Y' ön yüz (Y=y düzlemi, dışa -Y), '+Y' arka yüz, '-X', '+X'"""
    t = cq.Workplane('XY').text(txt, size, depth, fontPath=FONT, halign='center', valign='center', kind='bold')
    # metin XY düzleminde, Z yönünde kabarık -> yüze döndür
    if face == '-Y':
        t = t.rotate((0, 0, 0), (1, 0, 0), 90).translate((x, y, z))           # +Z -> -Y
    elif face == '+Y':
        t = t.rotate((0, 0, 0), (1, 0, 0), 90).rotate((0, 0, 0), (0, 0, 1), 180).translate((x, y, z))
    elif face == '+Z':
        t = t.translate((x, y, z))
    return t

parts = {}     # ad -> dict(wp, color, desc, group)
refs = {}

def add(name, wp, color, desc, group):
    parts[name] = dict(wp=wp, color=color, desc=desc, group=group)

DARK, DARK2, WHITE, WOOD_C, VIS = '#30343b', '#3b4048', '#f4f4f0', '#c89f6b', '#15171b'
INNER = '#4e79a7'

# ============================ ALT KAT: BÖLMELER ============================
def tab_top(s, tx, ty, w=24, d=12):
    """Üst tutturma tırnağı: güverteden havşalı M3 iner, somun tırnağın altında"""
    s = s.union(box(tx - w / 2, ty - d / 2, LOW - 5, w, d, 5))
    s = s.cut(cyl_z(tx, ty, LOW - 6, 7, M3)).cut(hex_z(tx, ty, LOW - 5 - 0.01, NUT_H))
    return s

def tab_bottom(s, tx, ty, w=24, d=12):
    s = s.union(box(tx - w / 2, ty - d / 2, 0, w, d, 4))
    return s.cut(wood_z(tx, ty, 4, 4))

DECK_BOLTS = []     # (x, y) güverteden alta inen havşalı cıvatalar

# ============================ ALT KAT: DİREKLER ============================
# Elektronik ve akü bölmeleri yok: güverteyi 6 direk taşır. Köşelerdeki motor tutuculardan en az 80 mm uzakta.
POSTS_SIDE = [(33.0, BY / 2), (BX - 33.0, BY / 2)]
POSTS_LAP = [(BX / 2, 120.0), (BX / 2, BY - 120.0)]                                    # güverte bindirme cıvatası buraya somunlanır
POST_W = 16.0

def direk(x, y, lap=False):
    s = box(x - POST_W / 2, y - POST_W / 2, 0, POST_W, POST_W, LOW)
    s = s.union(box(x - 16, y - 16, 0, 32, 32, 4))                               # taban flanşı
    for dx, dy in ((-10, -10), (10, 10)):
        s = s.cut(wood_z(x + dx, y + dy, 4, 4))
    s = s.cut(cyl_z(x, y, LOW - 16, 17, M3)).cut(hex_z(x, y, LOW - NUT_H - 0.3, NUT_H + 0.4))   # üstten somun yuvası
    DECK_BOLTS.append((x, y))
    return s

# ============================ ALT KAT: KAPUTLAR ============================
def kaput(cx, cy):
    """cx, cy: 0 veya 1 (sol/sağ, ön/arka). Motoru örten köşe kaputu, yükseklik = LOW"""
    x0 = 0 if cx == 0 else BX - HOOD_X
    y0 = 0 if cy == 0 else BY - HOOD_Y
    ox = 0 if cx == 0 else BX          # dış köşe
    oy = 0 if cy == 0 else BY
    s = rbox(x0, y0, 0, HOOD_X, HOOD_Y, LOW, RC, [(ox, oy)])
    inner = rbox(x0 + T, y0 + T, -1, HOOD_X - 2 * T, HOOD_Y - 2 * T, LOW - T + 1, RC - T, [(ox + (T if cx == 0 else -T), oy + (T if cy == 0 else -T))])
    s = s.cut(inner)
    # iç yüzler (robot içine bakan) büyük açıklıklı: motor kablosu ve montaj erişimi
    ix = x0 + HOOD_X - T if cx == 0 else x0
    iy = y0 + HOOD_Y - T if cy == 0 else y0
    s = s.cut(box(ix - 1, y0 + 12, -1, T + 2, HOOD_Y - 24, 70))
    s = s.cut(box(x0 + 12, iy - 1, -1, HOOD_X - 24, T + 2, 70))
    # dış yan yüz: motor mili / teker göbeği açıklığı (alttan açık, üstü yuvarlak)
    ax_y = MOTOR_AX_Y[cy]
    sx = x0 - 1 if cx == 0 else x0 + HOOD_X - T - 1
    s = s.cut(box(sx, ax_y - 28, -1, T + 2, 56, 50)).cut(cyl_x(sx, ax_y, 49, T + 2, 56))
    # motor tutucunun üstünden geçme: tutucu alanında duvarların alt 8.5 mm'si açık
    hx0 = -1 if cx == 0 else BX - HOLD_X - 2
    hy0 = -1 if cy == 0 else BY - HOLD_Y - 2
    s = s.cut(box(hx0, hy0, -1, HOLD_X + 3, HOLD_Y + 3, HOLD_T + 1.5))
    # alt tırnaklar duvarın kesilmemiş köşelerine yapışık (iç yüzlerin ortası kablo açıklığı)
    for (lx, ly) in [(86.0, 68.0), (86.0, 9.0), (9.0, 68.0)]:
        tx = lx if cx == 0 else BX - lx
        ty = ly if cy == 0 else BY - ly
        s = s.union(box(tx - 6.25, ty - 6.25, 0, 12.5, 12.5, 4)).cut(wood_z(tx, ty, 4, 4))
        s = s.cut(cyl_z(tx, ty, LOW - T - 1, T + 2, 9))          # tornavida erişim deliği (kaput üstünde)
    for (tx, ty) in [(x0 + HOOD_X / 2, y0 + HOOD_Y / 2)]:
        s = s.cut(cyl_z(tx, ty, LOW - T - 1, T + 2, M3))
        s = s.union(box(tx - 7, ty - 7, LOW - T - NUT_H - 1, 14, 14, NUT_H + 1)).cut(cyl_z(tx, ty, LOW - 10, 11, M3)).cut(hex_z(tx, ty, LOW - T - NUT_H - 1.01, NUT_H))
        DECK_BOLTS.append((tx, ty))
    return s

# ============================ ALT KAT: MOTOR YUVASI ============================
def _corner(sol, cx, cy):
    """Sol ön köşe için çizilen parçayı diğer köşelere aynalar"""
    if cx: sol = sol.mirror('YZ', basePointVector=(BX / 2, 0, 0))
    if cy: sol = sol.mirror('XZ', basePointVector=(0, BY / 2, 0))
    return sol

YV_X0, YV_X1 = 16.5, 24.5          # kelepçe bölgesi (kaputun vida tırnağının arkasında)
YV_BOLT_Y = [MOT_Y - 24.0, MOT_Y + 24.0]

MOT_LEN = 45.0                     # motorun ön yüzünden arka düz yüzüne (ölçüldü)
ST_X0, ST_X1 = MOT_FACE_X + MOT_LEN + 0.8, 64.0     # arka tırnakların ön yüzü (0.8 mm pay) ve flanşın sonu

def motor_yuvasi(cx, cy):
    """Basılmış kaputun bacakları arasına oturan motor yuvası. Ön duvardaki delik motorun kaçık göbeğini tutar
    (motor dönemez), redüktör beşikte yatar, üstten kelepçe sıkar. Tabana 4 sunta vidası."""
    r = MOT_D / 2 + 0.2
    fx = MOT_FACE_X
    s = box(0, MOT_Y - 19, 0, fx, 36.5, 28)                                        # ön duvar (kaput duvarıyla aynı hizada, bacakların arasında)
    s = s.union(box(fx, MOT_Y - 19, 0, YV_X0 - fx, 36.5, 12))                      # ön beşik
    s = s.union(box(YV_X0, MOT_Y - 28.5, 0, YV_X1 - YV_X0, 56.5, MOT_CZ - 0.2))    # kelepçe bloğu
    s = s.union(box(YV_X1, MOT_Y - 15, 0, ST_X1 - YV_X1, 30, 4))                       # arka flanş
    # arka destek: motorun Ø33 gövdesi burada yatar. Redüktör boyu 19..31 mm olsa da gövde bu aralıkta kalır;
    # kablo uçları daha arkada ve yukarıda, destek onlara değmez. Altındaki kanaldan istenirse kablo bağı geçer.
    s = s.cut(cyl_x(fx, MOT_Y, MOT_CZ, 32, 2 * r))                                 # redüktör yatağı (en uzun redüktöre kadar)
    s = s.cut(cyl_x(-1, MOT_Y, MOT_CZ - MOT_ECC, fx + 2, MOT_BOSS_D + 0.6))        # göbek deliği
    s = s.union(box(36, MOT_Y - 15, 0, 8, 30, 13).cut(cyl_x(35, MOT_Y, MOT_CZ, 10, 33.6)))        # arka beşik (alttan)
    # ARKA DAYAMA: motorun arka yüzünü SOLDAN ve SAĞDAN tutan iki tırnak. Orta, üst ve alt açık:
    # kablo uçları (üstte ve altta) ve arka göbek serbest. Motor boyu ölçüldü: ön yüzden arka yüze 45 mm.
    for sg in (-1, 1):
        y0 = MOT_Y + sg * 9 - (8 if sg < 0 else 0)
        s = s.union(box(ST_X0, y0, 0, 4.5, 8, MOT_CZ + 6))                                    # tırnak
        yr = MOT_Y + sg * 13 - 1.5
        rib = (cq.Workplane('XZ').polyline([(ST_X0 + 4.5, 0), (ST_X1, 0), (ST_X1, 4), (ST_X0 + 4.5, MOT_CZ)]).close().extrude(-3).translate((0, yr, 0)))
        s = s.union(rib)                                                                      # arkadan payanda
    for dy in (-10, 10):                                                           # ön vidalar (beşiğin dibinde çukurda)
        s = s.cut(wood_z(9.5, MOT_Y + dy, 4, 4)).cut(cyl_z(9.5, MOT_Y + dy, 4, 12, 8))
    for dy in (-10, 10):
        s = s.cut(wood_z(58, MOT_Y + dy * 0.55, 4, 4))
    xb = (YV_X0 + YV_X1) / 2
    for y, d in zip(YV_BOLT_Y, ('-y', '+y')):
        s = s.cut(cyl_z(xb, y, 4, 30, M3)).cut(side_nut(xb, y, 9.5, d))
    # KAPUT ALTI DOLGU: kaputun dış köşe duvarlarının altı eski tutucu için 7.5 mm açık basıldı.
    # Bu eşik o duvarların altına girer, kaput köşesi havada kalmaz (yuvayla tek parça).
    ring = rbox(0, 0, 0, HOOD_X, HOOD_Y, 7.4, RC, [(0, 0)]).cut(rbox(6, 6, -1, HOOD_X, HOOD_Y, 10, RC - 6, [(6, 6)]))
    sill = ring.intersect(box(0, 0, 0, HOLD_X + 1.5, 22.6, 7.4))
    s = s.union(sill).union(box(YV_X0, 4, 0, YV_X1 - YV_X0, MOT_Y - 28.5 - 4 + 0.1, 7.4))
    for (lx, ly) in [(9.5, MOT_Y - 10), (9.5, MOT_Y + 10), (58, MOT_Y - 5.5), (58, MOT_Y + 5.5)]:      # şablon için köşeye göre vida yerleri
        p = (BX - lx if cx else lx, BY - ly if cy else ly)
        if p not in BASE_SCREWS: BASE_SCREWS.append(p)
    return _corner(s, cx, cy)

def motor_kelepcesi(cx, cy):
    r = MOT_D / 2 + 0.2
    xb = (YV_X0 + YV_X1) / 2
    ring = cyl_x(YV_X0, MOT_Y, MOT_CZ, YV_X1 - YV_X0, 2 * r + 8).cut(box(YV_X0 - 1, MOT_Y - 40, MOT_CZ - 40, 12, 80, 40))
    s = ring.union(box(YV_X0, MOT_Y - 28.5, MOT_CZ, YV_X1 - YV_X0, 10, 5)).union(box(YV_X0, MOT_Y + 18.5, MOT_CZ, YV_X1 - YV_X0, 9.5, 5))
    s = s.cut(cyl_x(YV_X0 - 1, MOT_Y, MOT_CZ, 12, 2 * r))
    for y in YV_BOLT_Y:
        s = s.cut(cyl_z(xb, y, MOT_CZ - 1, 8, M3))
    return _corner(s, cx, cy)

# ============================ ALT KAT: ETEKLER ============================
def us_pod(cx, ang):
    """HC-SR04 bölmesi: dışa taşan açılı kutu. ang: 0 ileri, - sola, + sağa"""
    w, d, h = 58.0, 24.0, 40.0
    p = cq.Workplane('XY').box(w, d, h).translate((0, -d / 2, 0))
    p = p.cut(cq.Workplane('XY').box(w - 2 * T, d - T, h - 2 * T).translate((0, -d / 2 + T / 2 + 0.01, 0)))
    for sx in (-13, 13):
        p = p.cut(cq.Workplane('XZ').circle(8.4).extrude(-5).translate((sx, -d - 1, 0)))
    # kart tutucu raylar (kart 45 x 20)
    for sx in (-23.5, 23.5):
        p = p.union(cq.Workplane('XY').box(2, 6, h - 2 * T).translate((sx + (1.5 if sx > 0 else -1.5), -d + T + 3 + 2.5, 0)))
    p = p.rotate((0, 0, 0), (0, 0, 1), -ang)
    return p.translate((cx, 0, 40))

def on_etek():
    x0, w = HOOD_X, BX - 2 * HOOD_X
    s = box(x0, 0, 0, w, T, LOW)
    # sensör bölmeleri (orta düz, yanlar 35° dışa)
    s = s.cut(cyl_y(SW_HOLE[0][0], -1, SW_Z, T + 2, SW_D))
    for (cx, ang) in [(BX / 2, 0)]:
        pod = us_pod(cx, ang)
        s = s.union(pod)
        s = s.cut(cq.Workplane('XY').box(50, 10, 30).rotate((0, 0, 0), (0, 0, 1), -ang).translate((cx, 1.5, 40)))
    # isim
    s = s.union(text_on('-Y', BX / 2, 0, 72, NAME, 13, 1.2))
    # tırnaklar
    for tx in (x0 + 15, x0 + w - 15):
        s = s.union(box(tx - 10, T, 0, 20, 12, 4)).cut(wood_z(tx, T + 6, 4, 4))
    for tx in (x0 + 40, x0 + w - 40):
        s = tab_top(s, tx, T + 6, 20, 12); DECK_BOLTS.append((tx, T + 6))
    return s

def arka_etek():
    x0, w = HOOD_X, BX - 2 * HOOD_X
    s = box(x0, BY - T, 0, w, T, LOW)
    s = s.cut(cyl_y(SW_HOLE[1][0], BY - T - 1, SW_Z, T + 2, SW_D))
    for i in range(7):
        s = s.cut(box(x0 + 35 + i * 14, BY - T - 1, 25, 6, T + 2, 50))
    s = s.union(text_on('+Y', x0 + w - 26, BY, 96, 'RS-1', 10, 1.0))
    for tx in (x0 + 15, x0 + w - 15):
        s = s.union(box(tx - 10, BY - T - 12, 0, 20, 12, 4)).cut(wood_z(tx, BY - T - 6, 4, 4))
    for tx in (x0 + 40, x0 + w - 40):
        s = tab_top(s, tx, BY - T - 6, 20, 12); DECK_BOLTS.append((tx, BY - T - 6))
    return s

DOOR_Y0, DOOR_Y1 = HOOD_Y, BY - HOOD_Y      # 75..365
DOOR_SCREW_Y = [DOOR_Y0 + 45, DOOR_Y1 - 45]
DOOR_PIN_Y = [DOOR_Y0 + 25, DOOR_Y1 - 25]      # akü tepsisi (Y 143..300) yandan çıkarken takılmasın
DOOR_SCREW_Z, DOOR_PIN_Z = LOW - 12, 6.0

def yan_kapak(side):
    """side 0: sol (elektronik), 1: sağ (akü). Alttan iki pim, üstten iki M3 kelebek vida"""
    x0 = 0 if side == 0 else BX - T
    s = box(x0, DOOR_Y0 + 0.5, 0, T, DOOR_Y1 - DOOR_Y0 - 1, LOW - 0.5)
    inward = 1 if side == 0 else -1
    xin = x0 + T if side == 0 else x0
    for py in DOOR_PIN_Y:
        s = s.union(cyl_x(xin if side == 0 else xin - 8, py, DOOR_PIN_Z, 8, 4.6))
    for py in DOOR_SCREW_Y:
        s = s.cut(cyl_x(x0 - 1, py, DOOR_SCREW_Z, T + 2, M3))
    for i in range(3):
        for ys in (DOOR_Y0 + 9, DOOR_Y1 - 57):
            s = s.cut(box(x0 - 1, ys + i * 17, 25, T + 2, 7, 50))
    s = s.cut(cyl_x(x0 - 1, BY / 2, SW_Z, T + 2, SW_D))                             # anahtar deliği (ortada, sensörün üstünde)
    # tutamak
    s = s.union(box(x0 + (-8 if side == 0 else T), DOOR_Y1 - 62, 84, 8, 44, 8))
    # yan HC-SR04 bölmesi (dışa bakar)
    ang = 90 if side == 0 else -90
    pod = us_pod(0, ang).translate((x0 if side == 0 else x0 + T, BY / 2, 5))
    s = s.union(pod)
    s = s.cut(box((x0 - 3.5) if side == 0 else (x0 - 3.5), BY / 2 - 25, 30, 10, 50, 30))
    return s

def kapak_pim_yuvasi(side):
    """Suntaya vidalanan, kapak pimlerinin girdiği blok"""
    x0 = T + 0.5 if side == 0 else BX - T - 0.5 - 14
    s = cq.Workplane('XY')
    parts_ = None
    for py in DOOR_PIN_Y:
        b = box(x0, py - 12, 0, 14, 24, 12)
        b = b.cut(cyl_x(x0 - 1, py, DOOR_PIN_Z, 16, 5.4))
        b = b.cut(cyl_z(x0 + 7, py + (-7), -1, 14, WOOD)).cut(cyl_z(x0 + 7, py + 7, -1, 14, WOOD))
        BASE_SCREWS.extend([(x0 + 7, py - 7), (x0 + 7, py + 7)])
        b = b.cut(cyl_z(x0 + 7, py - 7, 5, 8, 8)).cut(cyl_z(x0 + 7, py + 7, 5, 8, 8))   # vida başı z=5'e iner: 3.5x10 suntaya 5 mm girer
        parts_ = b if parts_ is None else parts_.union(b)
    return parts_

def kapak_vida_kulagi(side):
    """Güverte altına bağlanan, kapak vidasının somununu tutan kulak"""
    x0 = T + 0.5 if side == 0 else BX - T - 0.5 - 16
    res = None
    for py in DOOR_SCREW_Y:
        b = box(x0, py - 12, DOOR_SCREW_Z - 8, 16, 24, LOW - (DOOR_SCREW_Z - 8))
        b = b.cut(cyl_x(x0 - 1, py, DOOR_SCREW_Z, 18, M3))
        nx = x0 + 6 if side == 0 else x0 + 16 - 6 - NUT_H
        b = b.cut(hex_x(nx, py, DOOR_SCREW_Z, NUT_H)).cut(box(nx, py - NUT_AF / 2, DOOR_SCREW_Z, NUT_H, NUT_AF, 20))   # somun yuvası (üstten)
        for dy in (-8, 8):      # güverteden inen M3x12 havşa, somun yandan kayar (içe doğru)
            b = b.cut(cyl_z(x0 + 8, py + dy, LOW - 14, 15, M3)).cut(side_nut(x0 + 8, py + dy, LOW - 5.8, '+x' if side == 0 else '-x'))
        res = b if res is None else res.union(b)
    return res

def door_lug_bolts():
    pts = []
    for side in (0, 1):
        x0 = T + 0.5 if side == 0 else BX - T - 0.5 - 16
        for py in DOOR_SCREW_Y:
            pts += [(x0 + 8, py - 8), (x0 + 8, py + 8)]
    return pts

# ================================ GÜVERTE / OMUZ ================================
SEAM_X, SEAM_Y = BX / 2, BY / 2

L2_DECK_BOLTS = []   # L2 parçalarından güverteye inen
SH_DOWN_BOLTS = []   # omuzdan L2 parçalarına inen (somun L2 flanşında)

# ================================ LAPTOP KATI ================================
def l2_kose(cx, cy):
    """L şekilli köşe duvarı: ön/arka yüzün yarısı + yan yüzün yarısı. Yükseklik L2_H"""
    xs = (UX0, SEAM_X) if cx == 0 else (SEAM_X, UX1)
    ys = (0, SEAM_Y) if cy == 0 else (SEAM_Y, BY)
    ox = UX0 if cx == 0 else UX1; oy = 0 if cy == 0 else BY
    s = rbox(xs[0], ys[0], L2_Z, xs[1] - xs[0], ys[1] - ys[0], L2_H, RU, [(ox, oy)])
    inner = rbox(xs[0] + (T if cx == 0 else -1), ys[0] + (T if cy == 0 else -1), L2_Z - 1,
                 xs[1] - xs[0] - T + 1, ys[1] - ys[0] - T + 1, L2_H + 2, RU - T,
                 [(ox + (T if cx == 0 else -T), oy + (T if cy == 0 else -T))])
    s = s.cut(inner)
    if cy == 1:     # arka yüz: laptop giriş açıklığı (X 35..405)
        s = s.cut(box(RAIL_XL + 5, BY - T - 1, L2_Z - 1, RAIL_XR - RAIL_XL - 5, T + 2, L2_H + 2))
    # flanşlar: alt (güverteye) ve üst (omuz altı)
    fl = []
    side_x = UX0 + T if cx == 0 else UX1 - T - 8
    for yy in ([60, 140] if cy == 0 else [BY - 140, BY - 60]):
        fl.append((side_x, yy - 10, 'x'))
    front_y = T if cy == 0 else BY - T - 12
    for xx in ([40, 120] if cx == 0 else [BX - 120, BX - 40]):
        if cy == 1 and RAIL_XL + 5 <= xx - 10 and xx + 10 <= RAIL_XR:
            continue
        fl.append((xx - 10, front_y, 'y'))
    for (fx, fy_, o) in fl:
        wx, wy = (8, 20) if o == 'x' else (20, 12)
        cxp, cyp = fx + wx / 2, fy_ + wy / 2
        s = s.union(box(fx, fy_, L2_Z, wx, wy, 4)).cut(wood_z(cxp, cyp, L2_Z + 4, 4))
        L2_DECK_BOLTS.append((cxp, cyp))
        s = s.union(box(fx, fy_, SH_Z - 5, wx, wy, 5)).cut(cyl_z(cxp, cyp, SH_Z - 6, 7, M3)).cut(hex_z(cxp, cyp, SH_Z - 5.01, NUT_H))
        SH_DOWN_BOLTS.append((cxp, cyp))
    # havalandırma (yan yüzler)
    # yan yüzde uzun pencere: laptopun yan portları ve hava çıkışı
    sx = UX0 - 1 if cx == 0 else UX1 - T - 1
    wy0, wy1 = (40, SEAM_Y - 12) if cy == 0 else (SEAM_Y + 12, BY - 40)     # laptopun yan portları boyunca
    s = s.cut(box(sx, wy0, L2_Z + 8, T + 2, wy1 - wy0, 28))
    return s

def laptop_ray(side, part):
    """Laptop kılavuz rayı (2 parça). Omuzu da taşır. Kablo pencereli."""
    x0 = RAIL_XL if side == 0 else RAIL_XR
    ym = (RAIL_Y0 + RAIL_Y1) / 2
    ya, yb = (RAIL_Y0, ym) if part == 0 else (ym, RAIL_Y1)
    s = box(x0, ya, L2_Z, 5, yb - ya, L2_H)
    fx = x0 + 5 if side == 0 else x0 - 12
    s = s.union(box(fx, ya + 5, L2_Z, 12, yb - ya - 10, LAP_FOOT))           # laptop ayağı
    s = s.cut(box(x0 - 1, ya + 12, L2_Z + 4, 7, yb - ya - 24, 20))          # uzun kablo penceresi: laptop yan portlarına dirsekli USB
    for yy in ((ya + 68, yb - 14) if part == 0 else (ya + 58, yb - 28)):   # köşe duvarı flanşlarından uzak
        cxp = x0 + (-4.5 if side == 0 else 9.5)             # vida, ray ile dış duvar arasındaki 9 mm şeritte
        ta, tb = min(cxp - 4.5, x0), max(cxp + 4.5, x0 + 5)
        s = s.union(box(ta, yy - 6, L2_Z, tb - ta, 12, 4)).cut(wood_z(cxp, yy, L2_Z + 4, 4))
        L2_DECK_BOLTS.append((cxp, yy))
        s = s.union(box(x0 - 1 if side == 0 else x0 - 1, yy - 6, SH_Z - 6, 7, 12, 6))
        s = s.cut(cyl_z(x0 + 2.5, yy, SH_Z - 7, 8, M3)).cut(hex_z(x0 + 2.5, yy, SH_Z - 6.01, NUT_H))
        SH_DOWN_BOLTS.append((x0 + 2.5, yy))
    return s

def laptop_durdurucu(part):
    xa, xb = (RAIL_XL + 5, SEAM_X) if part == 0 else (SEAM_X, RAIL_XR)
    s = box(xa, STOP_Y, L2_Z, xb - xa, 3, L2_H)
    s = s.union(box(xa, STOP_Y - 10, L2_Z, xb - xa, 10, 4))
    s = s.cut(cyl_z(DECK_CABLE[0], DECK_CABLE[1], L2_Z - 1, 6, DECK_CABLE[2] + 3))      # güverte kablo deliğinin üstü açık kalsın
    for k in ((0.3, 0.7) if part == 0 else (0.3, 0.7)):
        x = xa + (xb - xa) * k
        s = s.cut(wood_z(x, STOP_Y - 5, L2_Z + 4, 4)); L2_DECK_BOLTS.append((x, STOP_Y - 5))
    cs = CABLE_SLOT                                                             # kutudan inen kablolar laptopun ince ön kenarının üstünden öne geçer
    s = s.cut(box(cs[0] - 8, STOP_Y - 1, L2_Z + 26, cs[2] + 16, 5, L2_H))
    xm = xa + (xb - xa) * (0.15 if part == 0 else 0.85)       # üst blok kablo yarığından uzak
    s = s.union(box(xm - 8, STOP_Y - 12, SH_Z - 6, 16, 15, 6))
    s = s.cut(cyl_z(xm, STOP_Y - 5, SH_Z - 7, 8, M3)).cut(hex_z(xm, STOP_Y - 5, SH_Z - 6.01, NUT_H))
    SH_DOWN_BOLTS.append((xm, STOP_Y - 5))
    return s

def arka_kapak(part):
    xa, xb = (RAIL_XL + 5.3, SEAM_X - 0.3) if part == 0 else (SEAM_X + 0.3, RAIL_XR - 0.3)
    s = box(xa, HATCH_Y, L2_Z + 0.3, xb - xa, T, L2_H - 0.6)
    s = s.union(box(xa, HATCH_Y - 6, L2_Z + 0.3, xb - xa, 6, 3))           # alt dudak (kanala oturur)
    # kablo çentiği ve tutamak
    s = s.cut(box(xa + 20 if part == 0 else xb - 60, HATCH_Y - 7, L2_Z - 1, 40, T + 8, 10))
    s = s.union(box((xa + xb) / 2 - 25, HATCH_Y + T, L2_Z + 14, 50, 6, 6))
    # mıknatıs cepleri (üst köşeler, iç yüz) -> omuz altındaki çelik pullara
    for x in [m for m in HATCH_MAG_X if xa < m < xb]:          # mandal mili deliği
        s = s.cut(cyl_y(x, HATCH_Y - 1, LATCH_Z, T + 2, 6.6))
    s = s.union(text_on('+Y', (xa + xb) / 2 + (0 if part == 0 else 0), BY, L2_Z + 20, 'ALTAY' if part == 0 else 'RS-1', 9, 0.8)) if False else s
    return s

def arka_kapak_kanali():
    """Güverteye vidalanan U kanal, arka kapakların alt dudağı oturur (2 parça)"""
    res = []
    for part in (0, 1):
        xa, xb = (RAIL_XL + 5 + 14, SEAM_X) if part == 0 else (SEAM_X, RAIL_XR - 14)
        s = box(xa, HATCH_Y - 10, L2_Z, xb - xa, 3, 6)
        s = s.union(box(xa, HATCH_Y - 22, L2_Z, xb - xa, 12, 4))
        for k in (0.3, 0.7):
            x = xa + (xb - xa) * k
            s = s.cut(wood_z(x, HATCH_Y - 16, L2_Z + 4, 4)); L2_DECK_BOLTS.append((x, HATCH_Y - 16))
        res.append(s)
    return res

# ================================ OMUZ PLAKASI ================================
CARGO_BOLTS = []
# Kargo kutusu tam tabanlı; tabandan omuza 6 ağaç vidası
CARGO_SCREWS = [(C_X0 + 16, C_Y0 + 52), (C_X0 + C_W - 16, C_Y0 + 52), (C_X0 + 20, C_Y0 + 165), (C_X0 + C_W - 20, C_Y0 + 165),
                (C_X0 + 78, C_Y0 + C_D - 14), (C_X0 + C_W - 78, C_Y0 + C_D - 14)]
# ZED kulesi (kutudan bağımsız, omuz plakasına vidalanır; kutu tabanındaki boşluktan geçer)
ZT_BASE = (ZED_C[0] - 62, FC_Y0 + 4, 124.0, 42.0)                     # orta taban x0, y0, w, d
ZT_TABS = [(ZED_C[0] - 84, FC_Y0 + 16, 22.0, 16.0), (ZED_C[0] + 62, FC_Y0 + 16, 22.0, 16.0)]
TOWER_SCREWS = [(ZED_C[0] - 75, FC_Y0 + 24), (ZED_C[0] + 75, FC_Y0 + 24)]
SLED_T = 8.0
CR_X, CR_Y = ZED_L / 2 + 0.4 + 2.4, ZED_D / 2 + 0.3 + 2.4      # ZED beşiğinin dış yarı ölçüleri
ZL_X = 36.0                                                  # ZED mandalının X konumu (merkezden)
GPS_BOLTS = [(GPS_C[0], GPS_C[1] - GPS_D / 2 - 6), (GPS_C[0], GPS_C[1] + GPS_D / 2 + 6)]   # kulaklar kubbenin DIŞINDA: tornavida girer   # ray cıvatasından uzak

# ================================ KARGO KUTUSU ================================
def kargo_kutusu():
    x0, y0, z0, w, d, h = C_X0, C_Y0, C_Z, C_W, C_D, C_H
    s = rbox(x0, y0, z0, w, d, h, C_R)
    s = s.cut(rbox(x0 + T, y0 + T, z0 + T, w - 2 * T, d - 2 * T, h, C_R - T))
    # tabandan omuza ağaç vidaları
    for (x, y) in CARGO_SCREWS:
        s = s.cut(wood_z(x, y, z0 + T, T))
    # ZED kulesinin tabanı için boşluk (kule omuza vidalı durur, kutu üstünden geçer)
    bx, by, bw, bd = ZT_BASE
    s = s.cut(box(bx - 1, by - 1, z0 - 1, bw + 2, bd + 2, T + 2))
    s = s.cut(box(ZED_C[0] - 68, FC_Y0 + 3, z0 - 1, 136, 46.8, T + 2))                       # kızak yatağı da geçsin (kutu yukarıdan iner)
    s = s.cut(box(ZED_C[0] + ZL_X - 9, FC_Y0 - 0.01, z0 - 1, 18, 4, T + 2))                 # mandal ve vida başı
    for (tx, ty, tw, td) in ZT_TABS:
        s = s.cut(box(tx - 1, ty - 1, z0 - 1, tw + 2, td + 2, T + 2))
    # ZED penceresi
    zx, zy, zz = ZED_C
    s = s.cut(box(zx - 94, y0 - 1, zz - 40, 188, T + 2, 64))            # pencere: ZED kızağıyla birlikte buradan öne çıkar
    # vizör çerçevesi pim delikleri
    for (px, pz) in [(zx - 100, zz), (zx + 100, zz)]:
        s = s.cut(cyl_y(px, y0 - 1, pz, T + 2, 3.6))
    # ayırıcı panel kanalları (yan duvarlarda)
    for xw, sgn in ((x0 + T, 1), (x0 + w - T, -1)):
        for yy in (PART_Y0 - 3, PART_Y0 + 3.4):
            s = s.union(box(xw if sgn > 0 else xw - 4, yy, z0 + T, 4, 3, h - T - 2))
    # solenoid ve reed raf ayakları: kutuyla tek parça kolon + duvara bağlayan kaburga.
    # Raf plakası üstten M3 ile kolon başına vidalanır (kilit ayarı: plaka ile kolon arasına pul)
    zs = SOL_Z0 - 4
    for (bx, by) in SOL_LEG_BOSSES:
        s = s.union(box(bx - 5, by - 5, z0 + T - 0.5, 10, 10, zs - (z0 + T - 0.5)))
        s = s.cut(cyl_z(bx, by, zs - 14, 15, M3)).cut(side_nut(bx, by, zs - 7, '+x'))
    s = s.union(box(SOL_LEG_X - 1.5, y0 + T - 0.5, z0 + T - 0.5, 3, SOL_LEG_BOSSES[1][1] - (y0 + T - 0.5), zs - 10 - (z0 + T - 0.5)))
    zr_ = REED[2] - 3
    for (bx, by) in REED_LEG_BOSSES:
        s = s.union(box(bx - 5, by - 5, z0 + T - 0.5, 10, 10, zr_ - (z0 + T - 0.5)))
        s = s.cut(cyl_z(bx, by, zr_ - 14, 15, M3)).cut(side_nut(bx, by, zr_ - 7, '+y'))
        s = s.union(box(x0 + T - 0.5, by - 1.5, z0 + T - 0.5, bx - (x0 + T - 0.5), 3, zr_ - 10 - (z0 + T - 0.5)))
    # kablo yarığı (ön bölme tabanı -> omuz)
    cx, cy, cw, cd = CABLE_SLOT
    s = s.cut(box(cx, cy, z0 - 1, cw, cd, T + 2))
    # menteşe boğumları (arka)
    for hx in HX:
        s = s.union(box(hx - 6, y0 + d, HZ - 15, 12, LID_STOP_Y1 - (y0 + d), 20))
        s = s.union(box(hx - 6, HY + 4, HZ + 5, 12, LID_STOP_Y1 - HY - 4, 22))     # kapak durdurucu diş (kapak ~97° de dayanır)
        s = s.cut(cyl_x(hx - 7, HY, HZ, 14, M3))
    # KALKMAYA KARŞI: köşelerde 0.4 mm tutma pulları (baskıdan sonra maket bıçağıyla kesilir)
    k = C_R * (1 - 1 / math.sqrt(2))
    for sx in (0, 1):
        for sy in (0, 1):
            ex = x0 + k if sx == 0 else x0 + w - k
            ey = y0 + k if sy == 0 else y0 + d - k
            s = s.union(cyl_z(ex, ey, z0, 0.4, 30))
    # arka köşelerde taban gerilim yarıkları (köşeyi çeken büzülmeyi keser)
    for sx in (0, 1):
        cxs = x0 + 32 if sx == 0 else x0 + w - 32
        sl = cq.Workplane('XY').slot2D(44, 2, 45 if sx == 0 else -45).extrude(T + 2).translate((cxs, y0 + d - 32, z0 - 1))
        s = s.cut(sl)
    # isim (vizörün altında)
    s = s.union(text_on("-Y", zx, y0, C_Z + 22, NAME, 18, 0.8))
    return s

def ayirici_panel():
    x0 = C_X0 + T + 0.4
    w = C_W - 2 * T - 0.8
    s = box(x0, PART_Y0 + 0.2, C_Z + T, w, 3.0, C_H - T - 4)
    s = s.cut(box(x0 + w / 2 - 25, PART_Y0 - 1, C_TOP - 25, 50, 6, 30))      # tutma yeri
    return s

def vizor():
    zx, zy, zz = ZED_C
    s = rbox(zx - 108, C_Y0 - 4, zz - 48, 216, 4, 80, 0)
    s = s.edges('|Y').fillet(10)
    s = s.cut(box(zx - 94, C_Y0 - 5, zz - 40, 188, 6, 64))
    for px in (zx - 100, zx + 100):
        s = s.union(cyl_y(px, C_Y0, zz, 2.8, 3.0))
    return s

def _zed_tilt(obj):
    """Kamera 10° AŞAĞI bakar: ön taraf alçalır (X ekseni etrafında +açı)"""
    zx, zy, zz = ZED_C
    zb = zz - ZED_H / 2
    return obj.rotate((zx, zy, zb), (zx + 1, zy, zb), ZED_TILT)

def zed_kaidesi():
    """ZED kulesi: omuz plakasına 2 ağaç vidasıyla bağlanır, kargo kutusundan bağımsızdır.
    Üstünde 10° öne eğimli kızak yatağı var. ZED kızağıyla birlikte ÖNDEN itilerek takılır,
    arkadaki mıknatıs tutar; çıkarmak için öne çekilir (kutu takılıyken ön pencereden çıkar)."""
    zx, zy, zz = ZED_C
    zb = zz - ZED_H / 2                   # ZED alt yüzü (eğim ekseni)
    bx, by, bw, bd = ZT_BASE
    s = box(bx, by, C_Z, bw, bd, 4)
    for (tx, ty, tw, td) in ZT_TABS:
        s = s.union(box(tx, ty, C_Z, tw, td, 4))
    for (x, y) in TOWER_SCREWS:
        s = s.cut(wood_z(x, y, C_Z + 4, 4))
    legs = box(zx - 58, zy - 13, C_Z, 12, 30, zb - C_Z + 10).union(box(zx + 46, zy - 13, C_Z, 12, 30, zb - C_Z + 10))
    legs = legs.union(box(zx - 58, zy + 11, C_Z, 116, 4, zb - C_Z - 34))                      # arka bağlantı perdesi
    legs = legs.cut(_zed_tilt(box(zx - 120, zy - 80, zb - SLED_T - 1, 240, 200, 140)))        # üstleri eğik yatağa kadar
    s = s.union(legs)
    bz = zb - SLED_T
    bed = box(zx - 66, zy - 16, bz - 5, 132, 36, 5)
    for sg in (-1, 1):
        gx0 = zx - 66 if sg < 0 else zx + 60.4
        bed = bed.union(box(gx0, zy - 16, bz, 5.6, 36, 2.4))                               # kılavuz duvarı
        lx0 = zx - 66 if sg < 0 else zx + 57.5
        bed = bed.union(box(lx0, zy - 8, bz + 2.4, 8.5, 28, 2.1))                          # dudak: beşik kulağının üstünü tutar
    bed = bed.union(box(zx - 10, zy + 15.2, bz - 10, 20, 4.8, SLED_T + 6.5))               # arka dayama (beşiğin dili buraya dayanır)
    bed = bed.cut(box(zx - 9, zy - 17, bz - 11, 18, 32.2, 12))                             # beşik dili kanalı (öne açık)
    # ön mandal göbeği: M3x20 + fiberli somun, mandal bunun önünde döner
    px, pz = zx + ZL_X, bz - 11.5
    bed = bed.union(box(px - 8, zy - 17.9, bz - 18, 16, 17.9, 13))
    bed = bed.cut(cyl_y(px, zy - 19, pz, 19, M3)).cut(hex_y(px, zy - 9, pz, 4.4, NUT_AF + 0.2))
    bed = bed.cut(box(px - 3.0, zy - 9, bz - 19, 6.0, 4.4, 7.5))                           # somun alttan girer
    s = s.union(_zed_tilt(bed))
    return s

def zed_kizagi():
    """ZED beşiği: kamera üstten bastırılır, iki uçtaki tırnaklar üstüne kapanır (vida yok).
    Beşik kameranın üstünde kalır; kuleye önden itilir, öndeki mandal çevrilince kilitlenir."""
    zx, zy, zz = ZED_C
    zb = zz - ZED_H / 2
    bz = zb - SLED_T
    s = box(zx - 57, zy - 15, bz, 114, 30, SLED_T)
    s = s.union(box(zx - 60, zy - 15, bz, 120, 30, 2))                                        # kulaklar (dudakların altına girer)
    s = s.union(box(zx - 7, zy + 9, bz - 9, 14, 6, 9))                                        # arka dil
    s = s.union(box(zx - CR_X, zy - CR_Y, zb - 3, 2 * CR_X, 2 * CR_Y, 3))                     # taban
    for sg in (-1, 1):
        xw = zx + sg * CR_X - (2.4 if sg > 0 else 0)
        s = s.union(box(xw, zy - CR_Y, zb, 2.4, 2 * CR_Y, 36.3))                              # uç duvarı (üst kısmı esner)
        xr = zx + sg * CR_X - (6 if sg > 0 else 0)
        for y0 in (zy - CR_Y, zy + CR_Y - 2.4):
            s = s.union(box(xr, y0, zb, 6, 2.4, 12))                                          # alt köşe dönüşleri: ZED öne arkaya kaymaz
        xi = zx + sg * (CR_X - 2.4)
        hook = (cq.Workplane('XZ').polyline([(xi + sg * 0.1, zb + 33.3), (xi - sg * 1.4, zb + 33.3), (xi + sg * 0.1, zb + 36.3)]).close()
                .extrude(-20).translate((0, zy - 10, 0)))
        s = s.union(hook)                                                                     # tırnak
    s = s.cut(cyl_z(zx, zy, bz - 1, SLED_T + 2, 6.8))                                         # istenirse 1/4 inç kamera vidası
    return _zed_tilt(s)

def zed_mandali():
    """Kulenin önünde dönen mandal: dik iken beşiğin önünü kapatır, yana yatınca beşik öne çekilir"""
    zx, zy, zz = ZED_C
    zb = zz - ZED_H / 2
    px, pz = zx + ZL_X, zb - SLED_T - 11.5
    s = box(px - 5, zy - 21.2, pz, 10, 3, zb + 4 - pz).union(cyl_y(px, zy - 21.2, pz, 3, 12))
    s = s.cut(cyl_y(px, zy - 22, pz, 5, M3))
    return _zed_tilt(s)

SOL_LEG_X = C_X0 + 270.0
SOL_LEG_BOSSES = [(SOL_LEG_X, C_Y0 + 18.0), (SOL_LEG_X, C_Y0 + 44.0)]
REED_LEG_X = C_X0 + 44.0
REED_LEG_BOSSES = [(REED_LEG_X, C_Y0 + 42.0)]

def solenoid_rafi():
    """Kolonlara üstten vidalanan raf. Solenoid alttan 4 x M3x6 ile bağlanır (yarıklarla X ayarı),
    ayak altına pul/altlık konularak Z ayarı yapılır."""
    x0, x1 = SOL_X0 - 6, SOL_LEG_X + 5
    y0, y1 = FC_Y0 + 7, PART_Y0 - 2
    zb = C_Z + T
    s = box(x0, y0, SOL_Z0 - 4, x1 - x0, y1 - y0, 4)
    s = s.cut(box(TONGUE_X0 - 2, C_Y0 + 14, SOL_Z0 - 5, TONGUE_T + 4, 28, 6))          # dil geçişi
    # solenoidin alt yüzündeki 4 M3 dişli deliğe alttan vida: X yönünde ±3 mm ayar yarığı
    for (hx, hy) in SOL_HOLES:
        cx_, cy_ = SOL_X0 + hx, SOL_Y + hy
        s = s.union(box(cx_ - 7, cy_ - 4.5, SOL_Z0 - 6, 14, 9, 2))                  # 6 mm kalınlık: M3x8 vida
        s = s.cut(box(cx_ - 3, cy_ - 1.7, SOL_Z0 - 7, 6, 3.4, 8))
        s = s.cut(cyl_z(cx_ - 3, cy_, SOL_Z0 - 7, 8, 3.4)).cut(cyl_z(cx_ + 3, cy_, SOL_Z0 - 7, 8, 3.4))
    s = s.union(box(x0, y1 - 3, SOL_Z0 - 18, SOL_LEG_X - 6 - x0, 3, 14))                   # alt sertlik kaburgası (ZED arkasında)
    for (bx, by) in SOL_LEG_BOSSES:                                             # kolon başlarına üstten M3
        s = s.cut(cyl_z(bx, by, SOL_Z0 - 5, 6, M3))
    return s

def reed_rafi():
    x, y, zr, l, w, h = REED
    zb = C_Z + T
    bx, by = REED_LEG_BOSSES[0]
    s = box(bx - 5, y - 2, zr - 3, x + l + 2 - (bx - 5), by + 5 - (y - 2), 3)
    s = s.union(box(x + l, y - 2, zr - 3, 3, w + 4, 8))
    s = s.cut(cyl_z(bx, by, zr - 4, 5, M3))
    return s

def kapak():
    x0, y0, w, d = LID_X0, LID_Y0, LID_W, LID_D
    z = C_TOP
    s = rbox(x0, y0, z, w, d, LID_T, C_R + 2)
    rim = rbox(x0, y0, z + LID_T, w, d, RIM_H, C_R + 2).cut(rbox(x0 + RIM_W, y0 + RIM_W, z + LID_T - 1, w - 2 * RIM_W, d - 2 * RIM_W, RIM_H + 2, C_R + 2 - RIM_W))
    s = s.union(rim)
    s = s.edges('>Z').fillet(3)
    # menteşe boğumları
    for hx in HX:
        for sgn in (-1, 1):
            bx = hx + sgn * 12.5 - 5.5
            s = s.union(box(bx, C_Y0 + C_D - 2, z, 11, HY - (C_Y0 + C_D - 2) + 5, 10))
            s = s.cut(cyl_x(bx - 1, HY, HZ, 13, M3))
    # kargo menteşe boğumları için çentik (kapak açılırken arka kenar boğuma sürtmesin)
    for hx in HX:
        s = s.cut(box(hx - 6.5, HY - 22, z - 1, 13, 40, 40))
    # dil ve mıknatıs tutucusu cıvataları (üstten havşalı)
    for (x, y) in TONGUE_BOLTS + MAG_BOLTS:
        s = s.cut(csk_z(x, y, z + LID_T, LID_T + 1))
    # önde parmak girintisi (alt yüz)
    s = s.cut(box(BX / 2 - 35, y0 - 1, z - 0.01, 70, 14, 3))
    # isim (kenarlığın ön dış yüzü)
    s = s.union(text_on('-Y', BX / 2, y0, z + LID_T + RIM_H / 2, NAME, 8.5, 0.8))
    return s

TONGUE_BOLTS = [(TONGUE_X0 + TONGUE_T + 7, C_Y0 + 21.0), (TONGUE_X0 + TONGUE_T + 7, C_Y0 + 35.0)]   # solenoid gövdesinin dışında (M3x12 ucu çarpmasın)
MAG_BOLTS = [(REED[0] + REED[3] + 7, REED[1] + REED[4] / 2)]

def kilit_dili():
    x0 = TONGUE_X0
    s = box(x0, C_Y0 + 16, C_TOP - 40, TONGUE_T, 24, 40)
    s = s.cut(box(x0 - 1, SOL_Y - 8, SLUG_Z - 7, TONGUE_T + 2, 16, 14))        # pencere (dil 10x10, 2 mm oynama)
    s = s.union(box(x0 - 15, C_Y0 + 16, C_TOP - 4, TONGUE_T + 30, 24, 4))             # flanş
    for (x, y) in TONGUE_BOLTS:
        s = s.cut(cyl_z(x, y, C_TOP - 5, 6, M3)).cut(hex_z(x, y, C_TOP - 4.01, NUT_H))
    return s

def miknatis_tutucu():
    x0, y0, z0, l, w, h = REED
    s = box(x0 - 2, y0 - 1, C_TOP - 9, l + 16, w + 2, 9)
    s = s.cut(box(x0 + 2, y0 + 1, C_TOP - 8, l - 4, w - 2, 9))                 # MC-38 mıknatıs gövdesi yuvası (üstten)
    x, y = MAG_BOLTS[0]
    # somun üstte (M3x12 havşa yeter), yandan kayarak girer
    zn = C_TOP - 5.5
    s = s.cut(cyl_z(x, y, C_TOP - 10, 11, M3)).cut(hex_z(x, y, zn, NUT_H + 0.2))
    s = s.cut(box(x, y - NUT_AF / 2, zn, 20, NUT_AF, NUT_H + 0.2))
    return s

def gps_kubbesi():
    x, y = GPS_C
    z0 = SH_Z + SH_T
    s = rbox(x - GPS_W / 2, y - GPS_D / 2, z0, GPS_W, GPS_D, 26, 12)
    s = s.edges('>Z').fillet(8)
    s = s.cut(rbox(x - GPS_W / 2 + T, y - GPS_D / 2 + T, z0 - 1, GPS_W - 2 * T, GPS_D - 2 * T, 25, 9))
    for (bx, by) in GPS_BOLTS:                       # dış kulaklar (ön ve arka)
        ya = by - 6 if by < y else y + GPS_D / 2 - 1
        s = s.union(box(bx - 8, ya, z0, 16, 13, 4)).cut(wood_z(bx, by, z0 + 4, 4))
    return s

# ================================ KONTRPLAK PLAKALAR ================================
VENTS = [(x, 60 + i * 30, 26, 8) for i in range(8) for x in (C_X0 - 32, C_X0 + C_W + 6)
         if not (x > BX / 2 and 60 + i * 30 + 8 > GPS_C[1] - GPS_D / 2 - 22)]
MAGBAR_X = [(RAIL_XL + 6, BX / 2 - 0.5), (BX / 2 + 0.5, RAIL_XR - 1)]
MAGBAR_SCREWS = [(xa + 25, HATCH_Y - 15) for (xa, xb) in MAGBAR_X] + [(xb - 25, HATCH_Y - 15) for (xa, xb) in MAGBAR_X]

def plaka_holes(which):
    """CNC için delik listesi: {'m3': [...], 'pilot': [...], 'daire': [(x,y,d)], 'yarik': [(x,y,w,h)]}"""
    if which == 'taban':
        return dict(m3=[], pilot=list(BASE_SCREWS), daire=[], yarik=[])
    if which == 'guverte':
        return dict(m3=list(DECK_BOLTS) + door_lug_bolts(), pilot=list(L2_DECK_BOLTS),
                    daire=[DECK_CABLE], yarik=[])
    def uzak(v):     # cıvataya 6 mm'den yakın havalandırma yarığı açılmaz
        x, y, w, dd = v
        return all(math.hypot(max(x - px, 0, px - (x + w)), max(y - py, 0, py - (y + dd))) > 6.5 for (px, py) in SH_DOWN_BOLTS)
    return dict(m3=list(SH_DOWN_BOLTS), pilot=CARGO_SCREWS + TOWER_SCREWS + GPS_BOLTS + MAGBAR_SCREWS,
                daire=[GPS_HOLE], yarik=[CABLE_SLOT] + [v for v in VENTS if uzak(v)])

def plaka(which):
    z0, t = {'taban': (-BASE_T, BASE_T), 'guverte': (DECK_Z, DECK_T), 'omuz': (SH_Z, SH_T)}[which]
    s = rbox(UX0, 0, z0, UX1 - UX0, BY, t, RC if which == 'taban' else RU)
    h = plaka_holes(which)
    for (x, y) in h['m3']:
        s = s.cut(csk_z(x, y, z0 + t, t + 1))
    for (x, y) in h['pilot']:
        s = s.cut(cyl_z(x, y, z0 - 1, t + 2, 2.5))
    for (x, y, dd) in h['daire']:
        s = s.cut(cyl_z(x, y, z0 - 1, t + 2, dd))
    for (x, y, w, dd) in h['yarik']:
        s = s.cut(box(x, y, z0 - 1, w, dd, t + 2))
    return s

def miknatis_citasi(i):
    """Omuz plakasının altına alttan vidalanan çıta: arka kapak buna yaslanır, mandal kamı sarkan dudağın önüne geçer"""
    xa, xb = MAGBAR_X[i]
    s = box(xa, HATCH_Y - 8, SH_Z - 6, xb - xa, 8, 6)                         # dayama
    s = s.union(box(xa, HATCH_Y - 3, SH_Z - 13, xb - xa, 3, 7))               # sarkan dudak
    s = s.union(box(xa, HATCH_Y - 23, SH_Z - 4, xb - xa, 15.5, 4))
    for (x, y) in MAGBAR_SCREWS:
        if xa < x < xb:
            s = s.cut(wood_up(x, y, SH_Z - 4, 4))
    return s

def kapak_mandali(x):
    """Arka kapağın dışındaki çevirme kolu: kelebek + mil (kapağın içinden geçer) + kama"""
    y1 = BY
    s = cq.Workplane('XZ').slot2D(28, 11).extrude(-7).translate((x, y1 + 0.3, LATCH_Z))        # kelebek (dışarıda)
    s = s.union(cyl_y(x, HATCH_Y - 3.3, LATCH_Z, 3.3 + T + 0.3, 6.0))                           # mil
    s = s.union(box(x - 1.5, HATCH_Y - 5.3, LATCH_Z - 3, 3, 2.1, 6))                            # kama (kamın yarığına)
    s = s.cut(cyl_y(x, HATCH_Y - 6, LATCH_Z, 20, M3))
    return s

def mandal_kami(x):
    """İçerideki kam: dik iken çıtanın dudağının önüne geçer (kapak kilitli), yatay iken serbest"""
    ya, yb = HATCH_Y - 8.8, HATCH_Y - 3.3
    s = box(x - 5, ya, LATCH_Z, 10, yb - ya, 11.5).union(cyl_y(x, ya, LATCH_Z, yb - ya, 12))
    s = s.cut(cyl_y(x, ya - 1, LATCH_Z, 8, M3))
    s = s.cut(box(x - 1.7, yb - 2.2, LATCH_Z - 3.2, 3.4, 2.3, 6.4))                             # kama yarığı
    s = s.cut(hex_y(x, ya - 0.01, LATCH_Z, 2.7, NUT_AF + 0.2))                                  # somun yuvası (iç yüz)
    return s

# ================================ REFERANSLAR ================================
def build_refs():
    r = {}
    r['ref_sunta'] = (plaka('taban'), '#c8a26b')
    lw, ld, lh = LAP
    r['ref_laptop'] = (box(BX / 2 - lw / 2, STOP_Y + 3 + 1, L2_Z + LAP_FOOT + 0.3, lw, ld, lh), '#666666')
    zx, zy, zz = ZED_C
    z = box(zx - ZED_L / 2, zy - ZED_D / 2, zz - ZED_H / 2, ZED_L, ZED_D, ZED_H).rotate((zx, zy, zz - ZED_H / 2), (zx + 1, zy, zz - ZED_H / 2), ZED_TILT)
    r['ref_zed2'] = (z, '#111111')
    r['ref_solenoid'] = (box(SOL_X0, SOL_Y - SOL_BODY_W / 2, SOL_Z0, SOL_L, SOL_BODY_W, SOL_H).union(box(SOL_X0, SOL_Y - SOL_W / 2, SOL_Z0, SOL_L, SOL_W, 1)), '#9aa0a6')
    fx = SOL_X0 + SOL_L; zb_ = SLUG_Z - SLUG_H / 2
    wedge = (cq.Workplane('XZ').polyline([(fx, zb_), (fx + SOL_OUT, zb_), (fx + SOL_OUT, zb_ + 1.5), (fx, zb_ + SLUG_H)]).close()
             .extrude(-SLUG_W).translate((0, SOL_Y - SLUG_W / 2, 0)))
    r['ref_solenoid_dil'] = (wedge, '#d4a017')
    x, y, zr, l, w, h = REED
    r['ref_reed'] = (box(x, y, zr, l, w, h), '#eeeeee')
    fx, zs = MOT_FACE_X, MOT_CZ - MOT_ECC
    mot = (cyl_x(fx, MOT_Y, MOT_CZ, MOT_L, MOT_D).union(cyl_x(fx + MOT_L, MOT_Y, MOT_CZ, 22.7, 33)).union(cyl_x(fx + MOT_L + 22.7, MOT_Y, MOT_CZ, 3.5, 10))
           .union(box(fx + MOT_L + 22.7, MOT_Y - 2.5, MOT_CZ + 9, 5, 5, 4)).union(box(fx + MOT_L + 22.7, MOT_Y - 2.5, MOT_CZ - 13, 5, 5, 4))
           .union(cyl_x(fx - MOT_BOSS_L, MOT_Y, zs, MOT_BOSS_L, MOT_BOSS_D)).union(cyl_x(fx - MOT_BOSS_L - MOT_SHAFT_L, MOT_Y, zs, MOT_SHAFT_L, 6)))
    whl = cyl_x(-42, MOT_Y, zs, 35, 85)
    for i, (cx, cy) in enumerate([(0, 0), (1, 0), (0, 1), (1, 1)]):
        r[f'ref_motor_{i}'] = (_corner(mot, cx, cy), '#999999')
        r[f'ref_teker_{i}'] = (_corner(whl, cx, cy), '#1d1d1d')
    return r

# ================================ ÜRETİM ================================
def build():
    for i, (x, y) in enumerate(POSTS_SIDE):
        add(f'A09_direk_{i+1}', direk(x, y), INNER, 'Güverte direği (4 adet, hepsi aynı)', 'Alt kat')
    for i, (x, y) in enumerate(POSTS_LAP):
        add(f'A09_direk_{i+3}', direk(x, y, lap=True), INNER, 'Güverte direği (4 adet, hepsi aynı)', 'Alt kat')
    for i, (cx, cy) in enumerate([(0, 0), (1, 0), (0, 1), (1, 1)]):
        nm = ['sol_on', 'sag_on', 'sol_arka', 'sag_arka'][i]
        add(f'A03_motor_kaputu_{nm}', kaput(cx, cy), DARK, 'Köşe motor kaputu', 'Alt kat')
        add(f'A10_motor_yuvasi_{nm}', motor_yuvasi(cx, cy), INNER, 'Motor yuvası (kaputun bacakları arasına, tabana 4 sunta vidası)', 'Alt kat')
        add(f'A11_motor_kelepcesi_{nm}', motor_kelepcesi(cx, cy), INNER, 'Motor kelepçesi (2 x M3x20)', 'Alt kat')
    add('A04_on_etek_sensorlu', on_etek(), DARK, 'Ön etek, HC-SR04 bölmeli, anahtar delikli, ALTAY RS-1 yazılı', 'Alt kat')
    add('A05_arka_etek_anahtarli', arka_etek(), DARK, 'Arka etek, açma kapama anahtarı yuvalı', 'Alt kat')
    add('A06_yan_kapak_sol', yan_kapak(0), DARK2, 'Sol yan kapak (yan sensörlü, anahtar delikli)', 'Alt kat')
    add('A06_yan_kapak_sag', yan_kapak(1), DARK2, 'Sağ yan kapak (yan sensörlü, anahtar delikli)', 'Alt kat')
    add('A07_kapak_pim_yuvasi_sol', kapak_pim_yuvasi(0), INNER, 'Sol kapak pim yuvası (suntaya)', 'Alt kat')
    add('A07_kapak_pim_yuvasi_sag', kapak_pim_yuvasi(1), INNER, 'Sağ kapak pim yuvası (suntaya)', 'Alt kat')
    add('A08_kapak_vida_kulagi_sol', kapak_vida_kulagi(0), INNER, 'Sol kapak vida kulağı (güverte altına)', 'Alt kat')
    add('A08_kapak_vida_kulagi_sag', kapak_vida_kulagi(1), INNER, 'Sağ kapak vida kulağı (güverte altına)', 'Alt kat')
    # L2 (cıvata listelerini doldurur, güverteden önce)
    for i, (cx, cy) in enumerate([(0, 0), (1, 0), (0, 1), (1, 1)]):
        nm = ['sol_on', 'sag_on', 'sol_arka', 'sag_arka'][i]
        add(f'C01_laptop_kati_kose_{nm}', l2_kose(cx, cy), DARK, 'Laptop katı köşe duvarı', 'Laptop katı')
    for side in (0, 1):
        for part in (0, 1):
            add(f'C02_laptop_rayi_{["sol","sag"][side]}_{part+1}', laptop_ray(side, part), INNER, 'Laptop kılavuz rayı', 'Laptop katı')
    for part in (0, 1):
        add(f'C03_laptop_durdurucu_{part+1}', laptop_durdurucu(part), INNER, 'Laptop ön durdurucu', 'Laptop katı')
        add(f'C04_arka_kapak_{part+1}', arka_kapak(part), DARK2, 'Laptop arka kapağı (çevirme mandallı)', 'Laptop katı')
    for i, k in enumerate(arka_kapak_kanali()):
        add(f'C05_arka_kapak_kanali_{i+1}', k, INNER, 'Arka kapak alt kanalı', 'Laptop katı')
    for q in range(4):
        pass
    for i in range(2):
        add(f'C06_kapak_citasi_{i+1}', miknatis_citasi(i), INNER, 'Arka kapak dayama çıtası (omuz altına)', 'Laptop katı')
    for i, x in enumerate(HATCH_MAG_X):
        add(f'C07_kapak_mandali_{i+1}', kapak_mandali(x), DARK2, 'Arka kapak çevirme mandalı (dış kelebek)', 'Laptop katı')
        add(f'C08_mandal_kami_{i+1}', mandal_kami(x), INNER, 'Mandal kamı (içeride)', 'Laptop katı')
    add('E01_kargo_kutusu', kargo_kutusu(), WHITE, 'Kargo kutusu, ön bölmeli, ALTAY RS-1 yazılı', 'Kargo')
    add('E02_ayirici_panel', ayirici_panel(), '#e6e6e0', 'Ön bölme ayırıcı paneli (çıkarılabilir)', 'Kargo')
    add('E03_vizor', vizor(), VIS, 'ZED vizör çerçevesi', 'Kargo')
    add('E04_zed_kulesi', zed_kaidesi(), INNER, 'ZED 2 kulesi (omuza vidalanır, kızak yataklı, düz bakar)', 'Kargo')
    add('E07_zed_besigi', zed_kizagi(), '#e07b22', 'ZED 2 beşiği (kamera tırnaklarla oturur, vidasız)', 'Kargo')
    add('E08_zed_mandali', zed_mandali(), '#e07b22', 'ZED mandalı (çevirince beşiği kilitler)', 'Kargo')
    add('E05_solenoid_rafi', solenoid_rafi(), '#b07aa1', 'Solenoid rafı (kelepçeli, X ve Z ayarlı)', 'Kargo')
    add('E06_reed_rafi', reed_rafi(), '#b07aa1', 'Manyetik sensör rafı', 'Kargo')
    add('F01_tepsi_kapak', kapak(), WOOD_C, 'Tepsi kapak (garson tepsisi, menteşeli)', 'Kapak')
    add('F02_kilit_dili', kilit_dili(), '#b07aa1', 'Kilit dili (kapağa vidalanır)', 'Kapak')
    add('F03_miknatis_tutucu', miknatis_tutucu(), '#b07aa1', 'Mıknatıs tutucu (kapağa vidalanır)', 'Kapak')
    add('G01_gps_kubbesi', gps_kubbesi(), WHITE, 'GPS kubbesi', 'Omuz')
    add('B00_guverte_kontrplak', plaka('guverte'), '#c8a26b', 'Güverte: 400 x 340 x 6 kontrplak (basılmaz)', 'Kontrplak')
    add('D00_omuz_kontrplak', plaka('omuz'), '#c8a26b', 'Omuz: 400 x 340 x 6 kontrplak (basılmaz)', 'Kontrplak')
    refs.update(build_refs())

if __name__ == '__main__':
    import time
    t0 = time.time()
    build()
    report = {}
    for name, p in parts.items():
        v = p['wp'].val()
        bb = v.BoundingBox()
        dims = sorted([bb.xlen, bb.ylen, bb.zlen], reverse=True)
        report[name] = dict(boyut=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                            sigar=(dims[1] <= MAXP and dims[0] <= MAXP) or (sorted([bb.xlen, bb.ylen])[1] <= MAXP and max(bb.xlen, bb.ylen) <= MAXP),
                            hacim=round(v.Volume() / 1000, 1), valid=v.isValid(), desc=p['desc'], group=p['group'])
        cq.exporters.export(p['wp'], os.path.join(OUT, name + '.stl'), tolerance=0.05, angularTolerance=0.2)
    for name, (wp, col) in refs.items():
        cq.exporters.export(wp, os.path.join(OUT, name + '.stl'), tolerance=0.1, angularTolerance=0.3)
    json.dump({'parts': {k: v['color'] for k, v in parts.items()}, 'refs': {k: v[1] for k, v in refs.items()}}, open(os.path.join(OUT, 'colors.json'), 'w'))
    json.dump(report, open(os.path.join(OUT, 'report.json'), 'w'), ensure_ascii=False, indent=1)
    for k, v in report.items():
        print(('OK ' if v['sigar'] else '!! ') + ('' if v['valid'] else 'INVALID '), k, v['boyut'], v['hacim'])
    print('süre', round(time.time() - t0, 1))
