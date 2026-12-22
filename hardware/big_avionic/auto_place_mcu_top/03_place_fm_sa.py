"""MCU + TOP 合板自動擺放：約束式 FM 遞迴二分（初始分區）→ SA 精擺。純 Python，不需 KiCad。

  python3 03_place_fm_sa.py [--moves 600000] [--runs 8] [--seed 1]
輸入 model.json（02_extract_model.py 產生），輸出 placement.json + placement.svg + report.txt。

成本 = Σ 網權重·HPWL + λ·重疊面積 + 出界 + 物理約束（見 CONSTRAINTS）
  - GND 不計（走平面）；+3.3V 不計 HPWL，改用「去耦電容→最近 IC 電源腳」的虛擬 2 腳網
  - 連接器是 1-D 變數：選邊（= 選旋轉，開口永遠朝外）+ 沿邊位置
  - 被動件(R/C/FB)可翻面；IC/模組保持原本的面
"""
import json, math, random, re, sys, os, time, argparse
from collections import defaultdict
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
M = json.load(open(os.path.join(HERE, 'model.json')))
P = M['parts']; N = len(P)
OX, OY, OW, OH = M['outline']; XMIN, YMIN, XMAX, YMAX = OX, OY, OX + OW, OY + OH
CR = M['corner_r']; MARGIN = 0.3; OV_PAD = 0.1
ROTS = (0, 90, 180, 270)
idx = {p['ref']: i for i, p in enumerate(P)}

# ---------------------------------------------------------------- 分類
def kind(p):
    r, v = p['ref'], p['value']
    if r.startswith('H') and 'Mount' in p['fpid']: return 'hole'
    if r.startswith('J'): return 'conn'
    if re.match(r'(C|R|FB)\d', r): return 'passive'
    return 'part'
K = [kind(p) for p in P]
FIXED = [k == 'hole' for k in K]

# ---------------------------------------------------------------- 網路與權重
RAIL = re.compile(r'^(GND|\+3\.3V.*|\+5V|5V|BUCK_5V|\+USB_5V)$')
def net_weight(n):
    if re.search(r'HSE_', n): return 5.0
    if re.search(r'In\)$', n) and 'J10' in n: return 5.0       # GNSS RF 輸入
    if re.search(r'USB_D', n): return 3.0
    if re.search(r'SDIO_', n): return 2.0
    if re.search(r'SCK|SCL', n): return 1.5
    if n in ('RESET', 'BOOT0', 'BOOT1'): return 0.5
    return 1.0
nets = defaultdict(list)
for i, p in enumerate(P):
    for k, pd in enumerate(p['pads']):
        n = pd['net']
        if n and not n.startswith('unconnected') and not RAIL.match(n): nets[n].append((i, k))
NETS = [(n, w, pins) for n, pins in nets.items() if len({i for i, _ in pins}) >= 2 for w in [net_weight(n)]]
# 去耦電容 → 最近 IC 電源腳（以人工原始佈局決定「最近」）
def orig_pad(i, k):
    return P[i]['orig_pads'][k]
rail_pins = defaultdict(list)
for i, p in enumerate(P):
    for k, pd in enumerate(p['pads']):
        if pd['net'] and RAIL.match(pd['net']) and pd['net'] != 'GND': rail_pins[pd['net']].append((i, k))
for i, p in enumerate(P):
    if not re.match(r'C\d', p['ref']) or len(p['pads']) != 2: continue
    for k, pd in enumerate(p['pads']):
        n = pd['net']
        if n and RAIL.match(n) and n != 'GND':
            cx, cy = orig_pad(i, k)
            cands = [(math.hypot(cx - orig_pad(j, kk)[0], cy - orig_pad(j, kk)[1]), j, kk) for j, kk in rail_pins[n]
                     if re.match(r'U|Y|BZ|Q', P[j]['ref'])]
            if cands:
                _, j, kk = min(cands); NETS.append(('decap:' + p['ref'], 3.0, [(i, k), (j, kk)]))
PART_NETS = defaultdict(list)
for ni, (_, _, pins) in enumerate(NETS):
    for i in {i for i, _ in pins}: PART_NETS[i].append(ni)

# ---------------------------------------------------------------- 約束表（rect 間最小間距 mm）
def by_val(s): return [i for i, p in enumerate(P) if s in p['value'] or s in p['fpid']]
MAG = by_val('MMC5983')
SOURCES = [(by_val('Buzzer'), 25), (by_val('L_'), 12), (by_val('Screw_Terminal'), 15), (by_val('SW_Push'), 10),
           (by_val('microSD'), 12), (by_val('USB_C'), 10), ([idx['J5']], 12)]
GNSS = by_val('NEO-M9N'); GNSS_AWAY = [(by_val('Buzzer'), 10), (by_val('microSD'), 8)]
MOUNTED = by_val('ADXL375') + by_val('BMI088')       # 要靠近安裝孔（結構剛性）
PAIR_CONS = []                                       # (i, j, dmin, weight)
for srcs, d in SOURCES:
    for m in MAG:
        for s in srcs: PAIR_CONS.append((m, s, d, 4.0))
for srcs, d in GNSS_AWAY:
    for g in GNSS:
        for s in srcs: PAIR_CONS.append((g, s, d, 2.0))
HOLES = [i for i in range(N) if FIXED[i]]
PART_CONS = defaultdict(list)
for c in PAIR_CONS:
    PART_CONS[c[0]].append(c); PART_CONS[c[1]].append(c)

# ---------------------------------------------------------------- 狀態與連接器邊
def skey(side, rot): return f'{side}{rot}'
def box_of(i, side, rot): return P[i]['states'][skey(side, rot)]['box']

def conn_normals(i):
    """回傳 {rot: 外向法向量}：用人工原始佈局推出連接器開口朝哪個邊，再用焊盤旋轉方向校正旋轉正負號。"""
    p = P[i]; x, y, side, r0 = p['orig']; r0 = int(r0)
    b = box_of(i, side, r0); cx, cy = x + (b[0] + b[2]) / 2, y + (b[1] + b[3]) / 2
    d = {(1, 0): XMAX - cx, (-1, 0): cx - XMIN, (0, 1): YMAX - cy, (0, -1): cy - YMIN}
    n0 = min(d, key=d.get)
    pa = p['states'][skey(side, r0)]['pads']; pb = p['states'][skey(side, (r0 + 90) % 360)]['pads']
    k = max(range(len(pa)), key=lambda k: math.hypot(*pa[k]))
    sigma = 1 if (pa[k][0] * pb[k][1] - pa[k][1] * pb[k][0]) > 0 else -1
    out = {}; v = n0
    for s in range(4):
        out[(r0 + 90 * s) % 360] = v
        v = (-v[1], v[0]) if sigma > 0 else (v[1], -v[0])
    return out, n0
CONN = {i: conn_normals(i) for i in range(N) if K[i] == 'conn'}

# ---------------------------------------------------------------- 狀態物件
class State:
    __slots__ = ('x', 'y', 'side', 'rot', 'rect', 'pads')
def rect_of(i, x, y, side, rot):
    b = box_of(i, side, rot); return (x + b[0], y + b[1], x + b[2], y + b[3])

def conn_pos(i, rot, t):
    out, _ = CONN[i]; nx, ny = out[rot]; side = P[i]['orig'][2]
    b = box_of(i, side, rot)
    if nx == 1: return XMAX - MARGIN - b[2], t
    if nx == -1: return XMIN + MARGIN - b[0], t
    if ny == 1: return t, YMAX - MARGIN - b[3]
    return t, YMIN + MARGIN - b[1]

def out_of_bounds(r):
    v = 0.0
    if r[0] < XMIN + MARGIN: v += XMIN + MARGIN - r[0]
    if r[2] > XMAX - MARGIN: v += r[2] - (XMAX - MARGIN)
    if r[1] < YMIN + MARGIN: v += YMIN + MARGIN - r[1]
    if r[3] > YMAX - MARGIN: v += r[3] - (YMAX - MARGIN)
    for px, py, cx, cy in ((r[0], r[1], XMIN + CR, YMIN + CR), (r[2], r[1], XMAX - CR, YMIN + CR),
                           (r[0], r[3], XMIN + CR, YMAX - CR), (r[2], r[3], XMAX - CR, YMAX - CR)):
        if abs(px - cx) > 0 and ((px < XMIN + CR) if cx < (XMIN + XMAX) / 2 else (px > XMAX - CR)) and \
           ((py < YMIN + CR) if cy < (YMIN + YMAX) / 2 else (py > YMAX - CR)):
            e = math.hypot(px - cx, py - cy) - (CR - MARGIN)
            if e > 0: v += e
    return v

def gap(a, b):
    gx = max(a[0] - b[2], b[0] - a[2], 0); gy = max(a[1] - b[3], b[1] - a[3], 0)
    return math.hypot(gx, gy)

# ---------------------------------------------------------------- FM（加權、帶固定端點）
def fm_bisect(verts, side0, fixed_side, area, wnet, nets_v, lo, hi, rng, passes=10):
    """verts: 可動頂點；fixed_side: {v: 0/1} 外部/固定端點；回傳 {v: 0/1}。nets_v: [(w, [v...])]"""
    side = dict(fixed_side); side.update(side0)
    inc = defaultdict(list)
    for e, (w, vl) in enumerate(nets_v):
        for v in vl: inc[v].append(e)
    def cut():
        return sum(w for w, vl in nets_v if len({side[v] for v in vl}) > 1)
    a1 = lambda: sum(area[v] for v in verts if side[v])
    for _ in range(passes):
        cnt = [[0, 0] for _ in nets_v]
        for e, (w, vl) in enumerate(nets_v):
            for v in vl: cnt[e][side[v]] += 1
        cur = dict(side); locked = set(); A1 = a1(); c = cut(); best = c; bestside = dict(cur)
        for _s in range(len(verts)):
            bg = None
            for v in verts:
                if v in locked: continue
                s = cur[v]; na = A1 + (area[v] if s == 0 else -area[v])
                if not (lo <= na <= hi): continue
                g = 0.0
                for e in inc[v]:
                    w = nets_v[e][0]
                    if cnt[e][s] == 1: g += w
                    if cnt[e][1 - s] == 0: g -= w
                if bg is None or g > bg[0] or (g == bg[0] and rng.random() < 0.3): bg = (g, v)
            if bg is None: break
            g, v = bg; s = cur[v]
            for e in inc[v]: cnt[e][s] -= 1; cnt[e][1 - s] += 1
            A1 += area[v] if s == 0 else -area[v]; cur[v] = 1 - s; locked.add(v); c -= g
            if c < best - 1e-9: best = c; bestside = dict(cur)
        if all(bestside[v] == side[v] for v in verts): break
        side = bestside
    return {v: side[v] for v in verts}

def fm_initial(rng):
    """兩層遞迴二分：先左右，再上下 → 4 個象限；連接器 / 安裝孔當固定端點。回傳 {part: (qx, qy) 象限中心}"""
    cx, cy = (XMIN + XMAX) / 2, (YMIN + YMAX) / 2
    pos = {}
    area = {}
    for i in range(N):
        s, r = P[i]['orig'][2], int(P[i]['orig'][3]); b = box_of(i, s, r)
        area[i] = (b[2] - b[0]) * (b[3] - b[1])
        pos[i] = (P[i]['orig'][0], P[i]['orig'][1])
    # 連接器 / 孔的固定位置：用人工原始位置（連接器落在邊上）
    movable = [i for i in range(N) if K[i] in ('part', 'passive')]
    anchored = [i for i in range(N) if K[i] in ('conn', 'hole')]
    cur = {i: (cx, cy) for i in movable}
    for i in anchored: cur[i] = (min(max(pos[i][0], XMIN), XMAX), min(max(pos[i][1], YMIN), YMAX))
    netsv = [(w, sorted({i for i, _ in pins})) for _, w, pins in NETS]
    tot = sum(area[i] for i in movable)
    for axis in (0, 1):
        groups = defaultdict(list)
        for i in movable: groups[(round(cur[i][0 if axis else 1], 3), )].append(i)   # 依另一軸既有分組
        for g, vs in groups.items():
            fixed = {}
            for e_w, vl in netsv:
                pass
            ext = {}
            touched = set(vs)
            nv = []
            for w, vl in netsv:
                if touched & set(vl):
                    for v in vl:
                        if v not in touched: ext[v] = 1 if cur[v][axis] > (cx if axis == 0 else cy) else 0
                    nv.append((w, vl))
            if len(vs) < 2: continue
            s0 = {v: rng.randint(0, 1) for v in vs}
            ga = sum(area[v] for v in vs)
            r = fm_bisect(vs, s0, ext, area, None, nv, ga * 0.4, ga * 0.6, rng)
            half = (XMAX - XMIN) / 4 if axis == 0 else (YMAX - YMIN) / 4
            for v in vs:
                c = list(cur[v]); base = cx if axis == 0 else cy
                c[axis] = base + (half if r[v] else -half)
                if axis == 0 and False: pass
                cur[v] = tuple(c)
    return {i: cur[i] for i in movable}

# ---------------------------------------------------------------- SA 本體
class Placer:
    def __init__(self, seed, init_quads):
        self.rng = random.Random(seed)
        self.x = [0.0] * N; self.y = [0.0] * N
        self.side = [P[i]['orig'][2] for i in range(N)]
        self.rot = [int(P[i]['orig'][3]) % 360 for i in range(N)]
        self.t = [0.0] * N                           # 連接器沿邊位置
        for i in range(N):
            if K[i] == 'conn':
                x, y = P[i]['orig'][0], P[i]['orig'][1]
                out, _ = CONN[i]; r0 = int(P[i]['orig'][3]) % 360; nx, ny = out[r0]
                self.t[i] = y if nx else x
                self.rot[i] = r0; self.x[i], self.y[i] = conn_pos(i, r0, self.t[i])
            elif K[i] == 'hole': self.x[i], self.y[i] = P[i]['orig'][0], P[i]['orig'][1]
            else:
                qx, qy = init_quads[i]
                self.x[i] = qx + self.rng.uniform(-8, 8); self.y[i] = qy + self.rng.uniform(-8, 8)
        self.rect = [rect_of(i, self.x[i], self.y[i], self.side[i], self.rot[i]) for i in range(N)]
        self.pads = [self.pad_list(i) for i in range(N)]

    def pad_list(self, i):
        st = P[i]['states'][skey(self.side[i], self.rot[i])]['pads']; x, y = self.x[i], self.y[i]
        return [(x + a, y + b) for a, b in st]

    def hpwl(self, ni):
        _, w, pins = NETS[ni]; xs = [self.pads[i][k][0] for i, k in pins]; ys = [self.pads[i][k][1] for i, k in pins]
        return w * ((max(xs) - min(xs)) + (max(ys) - min(ys)))

    def ov(self, i, ri, lam, skip=None):
        s = 0.0; th = P[i]['through']; si = self.side[i]
        for j in range(N):
            if j == i or j == skip: continue
            if not (th or P[j]['through'] or self.side[j] == si): continue
            if FIXED[i] and FIXED[j]: continue
            rj = self.rect[j]
            w = min(ri[2], rj[2]) - max(ri[0], rj[0]) + OV_PAD
            if w <= 0: continue
            h = min(ri[3], rj[3]) - max(ri[1], rj[1]) + OV_PAD
            if h <= 0: continue
            s += w * h
        return s * lam

    def cons(self, i, ri):
        s = 0.0
        for (a, b, d, w) in PART_CONS.get(i, ()):
            j = b if a == i else a; g = gap(ri, self.rect[j])
            if g < d: s += w * (d - g) ** 2
        if i in MOUNTED:
            cx, cy = (ri[0] + ri[2]) / 2, (ri[1] + ri[3]) / 2
            dh = min(math.hypot(cx - self.x[h], cy - self.y[h]) for h in HOLES)
            if dh > 14: s += 0.5 * (dh - 14) ** 2
        return s

    def local(self, i, ri, lam, skip=None):
        return self.ov(i, ri, lam, skip) + (0 if FIXED[i] else lam * 3 * out_of_bounds(ri)) + self.cons(i, ri)

    def total(self, lam):
        c = sum(self.hpwl(n) for n in range(len(NETS)))
        loc = 0.0
        for i in range(N):
            loc += self.ov(i, self.rect[i], lam) / 2 + (0 if FIXED[i] else lam * 3 * out_of_bounds(self.rect[i])) + self.cons(i, self.rect[i]) / 2
        return c + loc

    # 一次移動：回傳是否接受
    def move(self, T, T0, lam):
        rng = self.rng; i = rng.randrange(N)
        while FIXED[i]: i = rng.randrange(N)
        kind_i = K[i]
        old = (self.x[i], self.y[i], self.side[i], self.rot[i], self.t[i])
        new_x, new_y, new_side, new_rot, new_t = old
        sigma = max(0.4, 12.0 * T / T0)
        r = rng.random()
        if kind_i == 'conn':
            out, _ = CONN[i]
            if r < 0.06: new_rot = rng.choice(list(out))
            new_t = old[4] + rng.gauss(0, sigma * 1.5) if r >= 0.06 else rng.uniform(YMIN if out[new_rot][0] else XMIN, YMAX if out[new_rot][0] else XMAX)
            new_x, new_y = conn_pos(i, new_rot, new_t)
        else:
            if r < 0.70: new_x += rng.gauss(0, sigma); new_y += rng.gauss(0, sigma)
            elif r < 0.85: new_rot = rng.choice(ROTS)
            elif r < 0.93 and kind_i == 'passive': new_side = 'B' if old[2] == 'F' else 'F'
            else:   # 交換
                cand = [j for j in range(N) if j != i and K[j] in ('part', 'passive') and K[j] == kind_i]
                return self.swap(i, rng.choice(cand), T, lam) if cand else False
        ri = rect_of(i, new_x, new_y, new_side, new_rot)
        nets_i = PART_NETS[i]
        h_old = sum(self.hpwl(n) for n in nets_i); l_old = self.local(i, self.rect[i], lam)
        old_pads, old_rect = self.pads[i], self.rect[i]
        self.x[i], self.y[i], self.side[i], self.rot[i], self.t[i] = new_x, new_y, new_side, new_rot, new_t
        self.pads[i] = self.pad_list(i); self.rect[i] = ri
        h_new = sum(self.hpwl(n) for n in nets_i); l_new = self.local(i, ri, lam)
        d = (h_new + l_new) - (h_old + l_old)
        if d <= 0 or rng.random() < math.exp(-d / T): return True
        self.x[i], self.y[i], self.side[i], self.rot[i], self.t[i] = old
        self.pads[i] = old_pads; self.rect[i] = old_rect
        return False

    def swap(self, i, j, T, lam):
        ni = set(PART_NETS[i]) | set(PART_NETS[j])
        h_old = sum(self.hpwl(n) for n in ni)
        l_old = self.local(i, self.rect[i], lam) + self.local(j, self.rect[j], lam, skip=i) - 0  # i-j 對只算一次
        oi = (self.x[i], self.y[i]); oj = (self.x[j], self.y[j]); ri0, rj0 = self.rect[i], self.rect[j]; pi0, pj0 = self.pads[i], self.pads[j]
        self.x[i], self.y[i], self.x[j], self.y[j] = oj[0], oj[1], oi[0], oi[1]
        self.rect[i] = rect_of(i, self.x[i], self.y[i], self.side[i], self.rot[i]); self.rect[j] = rect_of(j, self.x[j], self.y[j], self.side[j], self.rot[j])
        self.pads[i] = self.pad_list(i); self.pads[j] = self.pad_list(j)
        h_new = sum(self.hpwl(n) for n in ni)
        l_new = self.local(i, self.rect[i], lam) + self.local(j, self.rect[j], lam, skip=i)
        d = (h_new + l_new) - (h_old + l_old)
        if d <= 0 or self.rng.random() < math.exp(-d / T): return True
        self.x[i], self.y[i], self.x[j], self.y[j] = oi[0], oi[1], oj[0], oj[1]
        self.rect[i], self.rect[j] = ri0, rj0; self.pads[i], self.pads[j] = pi0, pj0
        return False

    def run(self, moves, T0=4.0, T1=0.03, lam0=2.0, lam1=300.0):
        a = (T1 / T0) ** (1 / moves); b = (lam1 / lam0) ** (1 / moves); T, lam = T0, lam0; acc = 0
        for m in range(moves):
            acc += self.move(T, T0, lam); T *= a; lam *= b
        return acc / moves

    def metrics(self):
        raw = sum(self.hpwl(n) / NETS[n][1] for n in range(len(NETS)) if not NETS[n][0].startswith('decap'))
        wt = sum(self.hpwl(n) for n in range(len(NETS)))
        ovl = sum(self.ov(i, self.rect[i], 1.0) for i in range(N)) / 2
        oob = sum(out_of_bounds(self.rect[i]) for i in range(N) if not FIXED[i])
        con = sum(self.cons(i, self.rect[i]) for i in range(N))
        return dict(hpwl_raw=raw, hpwl_weighted=wt, overlap_mm2=ovl, out_of_bounds_mm=oob, constraint_pen=con)

def run_seed(args):
    seed, moves = args
    rng = random.Random(seed); q = fm_initial(rng)
    pl = Placer(seed, q); t = time.time(); acc = pl.run(moves); m = pl.metrics(); m['acc'] = acc; m['sec'] = time.time() - t
    m['score'] = m['hpwl_weighted'] + 400 * m['overlap_mm2'] + 400 * m['out_of_bounds_mm'] + m['constraint_pen']
    return seed, m, dict(x=pl.x, y=pl.y, side=pl.side, rot=pl.rot)

def baseline_metrics():
    """人工原始佈局（MCU 與 TOP 各自獨立的板）：對每條網分板量 HPWL（跨板網路在原本是兩段）"""
    tot = 0.0
    for n, w, pins in NETS:
        if n.startswith('decap'): continue
        for grp in (False, True):
            pp = [orig_pad(i, k) for i, k in pins if P[i]['top'] == grp]
            if len(pp) >= 2:
                xs = [a for a, _ in pp]; ys = [b for _, b in pp]; tot += (max(xs) - min(xs)) + (max(ys) - min(ys))
    return tot

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--moves', type=int, default=600000); ap.add_argument('--runs', type=int, default=8)
    ap.add_argument('--seed', type=int, default=1); a = ap.parse_args()
    print(f'parts={N} nets={len(NETS)} (含虛擬去耦網 {sum(1 for n in NETS if n[0].startswith("decap"))})  connectors={len(CONN)}  holes={len(HOLES)}')
    base = baseline_metrics(); print(f'人工佈局基準（MCU/TOP 兩板分開，原始 HPWL，不含去耦虛擬網）: {base:.0f} mm')
    with Pool(min(a.runs, os.cpu_count() or 4)) as pool:
        res = pool.map(run_seed, [(a.seed + k, a.moves) for k in range(a.runs)])
    res.sort(key=lambda r: r[1]['score'])
    for s, m, _ in res:
        print(f"seed {s}: score={m['score']:.0f} hpwl_raw={m['hpwl_raw']:.0f} overlap={m['overlap_mm2']:.3f} oob={m['out_of_bounds_mm']:.2f} cons={m['constraint_pen']:.1f} acc={m['acc']:.2f} {m['sec']:.0f}s")
    s, m, st = res[0]
    json.dump(dict(seed=s, metrics=m, baseline_hpwl=base, parts=[dict(ref=P[i]['ref'], x=st['x'][i], y=st['y'][i], side=st['side'][i], rot=st['rot'][i]) for i in range(N)]),
              open(os.path.join(HERE, 'placement.json'), 'w'), indent=1)
    print('best seed', s, 'saved placement.json')
