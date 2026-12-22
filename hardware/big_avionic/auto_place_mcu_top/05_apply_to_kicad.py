"""placement.json → MCU_TOP_placed.kicad_pcb（KiCad 內建 python 執行）。操作順序與 02_extract_model 一致：先移到原點→翻面→設旋轉→移到目標。"""
import pcbnew, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); V = pcbnew.VECTOR2I
b = pcbnew.LoadBoard(os.path.join(HERE, 'MCU_TOP_unplaced.kicad_pcb'))
pl = {q['ref']: q for q in json.load(open(os.path.join(HERE, sys.argv[1] if len(sys.argv) > 1 else 'placement.json')))['parts']}
n = 0
for f in b.GetFootprints():
    q = pl.get(f.GetReference())
    if not q or f.GetReference().startswith('H'): continue
    f.SetPosition(V(0, 0))
    want = q['side']
    if ('B' if f.IsFlipped() else 'F') != want: f.Flip(V(0, 0), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    f.SetOrientationDegrees(q['rot']); f.SetPosition(V(0, 0))
    f.Move(V(pcbnew.FromMM(q['x']), pcbnew.FromMM(q['y']))); n += 1
out = os.path.join(HERE, sys.argv[2] if len(sys.argv) > 2 else 'MCU_TOP_placed.kicad_pcb')
b.Save(out); print('placed', n, '->', out)
