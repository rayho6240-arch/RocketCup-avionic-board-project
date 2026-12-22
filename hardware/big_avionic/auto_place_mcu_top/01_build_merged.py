"""把 Second_layer_MCU 與 top_layer 兩塊 68x68 板的元件併進同一份 .kicad_pcb（尚未擺放）。

- 底板 = Second_layer_MCU（沿用外框與四個安裝孔）
- TOP 板元件位號 +100（U1→U101…），避免與 MCU 撞號；同名網路（GND/+3.3V/I2C1_SCL…）自動合併
- 兩板之間的純連結用 JST 連接器移除（MCU.J9、TOP.J1、TOP.J3），改成走線
- 舊走線 / 過孔 / 銅區全部清掉（擺放變了就全失效）
用 KiCad 內建 python 執行：.../Python.framework/Versions/3.9/bin/python3 01_build_merged.py
"""
import pcbnew, re, json, os
HERE = os.path.dirname(os.path.abspath(__file__)); B = os.path.join(HERE, '..')
mcu = pcbnew.LoadBoard(os.path.join(B, 'Second_layer_MCU/Second_layer_MCU.kicad_pcb'))
top = pcbnew.LoadBoard(os.path.join(B, 'top_layer/top_layer.kicad_pcb'))

_keep = []  # 保留 Python 端參考，避免 swig 物件被 GC 釋放後 C++ 端 double-free（segfault）
for t in list(mcu.GetTracks()): mcu.Remove(t); _keep.append(t)
for z in list(mcu.Zones()): mcu.Remove(z); _keep.append(z)
for f in list(mcu.GetFootprints()):
    if f.GetReference() in ('J9',) or f.GetReference().startswith('G***'): mcu.Remove(f); _keep.append(f)

def newref(r):
    m = re.match(r'([A-Za-z]+)(\d+)$', r)
    return f'{m.group(1)}{int(m.group(2)) + 100}' if m else None
refmap = {}
for f in top.GetFootprints():
    r = f.GetReference()
    if r in ('J1', 'J3') or r.startswith(('H', 'G***', 'REF')): continue
    nr = newref(r)
    if not nr: print('skip', r); continue
    refmap[r] = nr
local = lambda n: re.sub(r'\(([A-Za-z]+)(\d+)([-)])', lambda m: f'({m.group(1)}{int(m.group(2))+100}{m.group(3)}', n) if n.startswith('Net-(') else n

dx, dy = pcbnew.FromMM(-2.2), pcbnew.FromMM(12.7)
for f in top.GetFootprints():
    r = f.GetReference()
    if r not in refmap: continue
    n = pcbnew.FOOTPRINT(f); n.SetReference(refmap[r])
    for p in n.Pads():
        nn = p.GetNetname()
        if nn:
            nn = local(nn); ni = mcu.FindNet(nn)
            if ni is None:
                ni = pcbnew.NETINFO_ITEM(mcu, nn); mcu.Add(ni)
            p.SetNet(ni)
    mcu.Add(n); n.Move(pcbnew.VECTOR2I(dx, dy))
mcu.Save(os.path.join(HERE, 'MCU_TOP_unplaced.kicad_pcb'))
json.dump(refmap, open(os.path.join(HERE, 'top_refmap.json'), 'w'), indent=1)
print('footprints', len(list(mcu.GetFootprints())), 'nets', mcu.GetNetCount(), 'top parts', len(refmap))
