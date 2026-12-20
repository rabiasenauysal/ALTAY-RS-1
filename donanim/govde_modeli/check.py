import altay, itertools, time
altay.build()
items = {k: v['wp'].val() for k, v in altay.parts.items()}
items.update({k: v[0].val() for k, v in altay.refs.items()})
names = list(items)
bbs = {k: items[k].BoundingBox() for k in names}
def ov(a, b):
    A, Bb = bbs[a], bbs[b]
    return not (A.xmax <= Bb.xmin or Bb.xmax <= A.xmin or A.ymax <= Bb.ymin or Bb.ymax <= A.ymin or A.zmax <= Bb.zmin or Bb.zmax <= A.zmin)
bad = []
t = time.time()
for a, b in itertools.combinations(names, 2):
    if a.startswith('ref_') and b.startswith('ref_'): continue
    if not ov(a, b): continue
    try:
        v = items[a].intersect(items[b]).Volume()
    except Exception as e:
        v = -1
    if v > 0.5 or v < 0:
        bad.append((round(v, 1), a, b))
for r in sorted(bad, reverse=True): print(r)
print('toplam cakisma', len(bad), 'sure', round(time.time() - t))
