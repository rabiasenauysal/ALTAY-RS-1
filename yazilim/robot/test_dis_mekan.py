# DisMekan'ı ROS olmadan sahte düğümle dener: git, 10 Hz tick, kayıt
import sys, types, time, json, math, os
os.environ['HOME'] = '/tmp/testhome_stub'
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
for ad in ['nav_msgs', 'nav_msgs.msg', 'std_msgs', 'std_msgs.msg', 'rclpy', 'rclpy.qos']:
    sys.modules[ad] = types.ModuleType(ad)
sys.modules['nav_msgs.msg'].Odometry = object
sys.modules['std_msgs.msg'].String = object
q = sys.modules['rclpy.qos']
q.QoSProfile = lambda **k: None
q.ReliabilityPolicy = q.DurabilityPolicy = q.HistoryPolicy = types.SimpleNamespace(BEST_EFFORT=0, VOLATILE=0, KEEP_LAST=0)
import gps_okuyucu
class SahteGPS:
    def __init__(self, log): self.dinleyiciler = []; self.d = {'var': False, 'fix': 0, 'uydu': 0, 'hdop': None, 'lat': None, 'lon': None, 'port': '/dev/ttyUSB0', 'hata': '', 'hz': 5}
    def durum(self): return dict(self.d)
    def kapat(self): pass
gps_okuyucu.GPS = SahteGPS
class Dugum:
    def __init__(self): self.abone = {}; self.zaman = []
    def create_subscription(self, tip, konu, f, q): self.abone[konu] = f
    def create_timer(self, dt, f): self.zaman.append(f)
class Panel:
    def log(self, m, s='bilgi'): print(f'  [{s}] {m}')
import dis_veri as dv, dis_mekan as dm
ref = (39.78, 34.80)
dv.yer_ekle('D Blok', *dv.latlon(60, 0, ref))
dv.yol_ekle([dv.latlon(0, 0, ref), dv.latlon(60, 0, ref)], 'kaldırım')
n = Dugum(); durum = {}
d = dm.DisMekan(n, Panel(), durum, lambda: {'fren': 0, 't': time.time()})
print('fix yokken git:', d.git('D Blok'))
# sahte veriler
x = 0.0
def adim(x):
    od = types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=0.0), orientation=types.SimpleNamespace(x=0, y=0, z=0, w=1))))
    n.abone['/zed/zed_node/odom'](od)
    lat, lon = dv.latlon(x, 0.3, ref)
    d.gps.d.update(var=True, fix=3, uydu=8, hdop=1.0, lat=lat, lon=lon)
    d._gps_geldi({'lat': lat, 'lon': lon, 'hdop': 1.0})
    n.abone['/altay/kaldirim'](types.SimpleNamespace(data=json.dumps({'kayma': 0.1, 'aci': 0.0, 'guven': 0.8, 'engel_m': None})))
    n.zaman[0]()
for i in range(5): adim(0.0); time.sleep(0.01)
print('git:', d.git('D Blok'))
print('kayıt:', d.kayit_basla('A-D deneme', 'Başlangıç'))
for i in range(2500):
    v, w = d.komut()
    x += v * 0.1
    adim(x)
    if not d.gidiyor(): break
print('x =', round(x, 1), 'aşama:', durum['dis']['asama'], '|', durum['dis']['mesaj'])
print('kayıt bitir:', d.kayit_bitir('Varış'))
print([y['ad'] for y in dv.yukle()['yerler']], [y['ad'] for y in dv.yukle()['yollar']])
print(json.load(open('/tmp/altay_dis_rota.json')).keys())
