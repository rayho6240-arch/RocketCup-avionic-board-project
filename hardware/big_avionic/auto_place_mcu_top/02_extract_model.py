"""從 MCU_TOP_unplaced.kicad_pcb 抽出擺放模型 model.json（給 03_place_fm_sa.py 用）。
每個元件預先在 8 種狀態（F/B × 0/90/180/270）量好焊盤偏移與 courtyard 外框，
擺放時不需要自己推 KiCad 的旋轉 / 翻面座標轉換，之後 04_apply 用同樣的操作順序寫回。
"""
import pcbnew, json, os, math, re
HERE = os.path.dirname(os.path.abspath(__file__)); mm = pcbnew.ToMM
b = pcbnew.LoadBoard(os.path.join(HERE, 'MCU_TOP_unplaced.kicad_pcb'))
refmap = json.load(open(os.path.join(HERE, 'top_refmap.json'))); top_refs = set(refmap.values())
bb = b.GetBoardEdgesBoundingBox()
radius = max([mm(d.GetRadius()) for d in b.GetDrawings() if d.GetLayerName() == 'Edge.Cuts' and d.GetShape() == pcbnew.SHAPE_T_ARC] or [0])
model = dict(outline=[mm(bb.GetX()), mm(bb.GetY()), mm(bb.GetWidth()), mm(bb.GetHeight())], corner_r=radius, parts=[])
V = pcbnew.VECTOR2I
for f in b.GetFootprints():
    ref = f.GetReference()
    side0 = 'B' if f.IsFlipped() else 'F'; rot0 = f.GetOrientationDegrees() % 360
    p0 = f.GetPosition()
    through = any(p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) for p in f.Pads())
    part = dict(ref=ref, value=f.GetValue(), fpid=f.GetFPIDAsString(), orig=[mm(p0.x), mm(p0.y), side0, rot0],
                top=ref in top_refs, through=through, nopad=len(f.Pads()) == 0,
                pads=[dict(num=p.GetNumber(), net=p.GetNetname()) for p in f.Pads()], states={})
    part['orig_pads'] = [[mm(p.GetPosition().x), mm(p.GetPosition().y)] for p in f.Pads()]  # 人工原始佈局的實際焊盤座標（驗證/基準用）
    # 掃 8 種狀態（先正面 0°，再依序翻面 / 旋轉）
    f.SetPosition(V(0, 0))
    if side0 == 'B': f.Flip(V(0, 0), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    for side in 'FB':
        for rot in (0, 90, 180, 270):
            cur = 'B' if f.IsFlipped() else 'F'
            if cur != side: f.Flip(V(0, 0), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
            f.SetOrientationDegrees(rot); f.SetPosition(V(0, 0))
            cy = f.GetCourtyard(pcbnew.B_CrtYd if side == 'B' else pcbnew.F_CrtYd)
            r = cy.BBox() if cy.OutlineCount() else f.GetBoundingBox(False)
            part['states'][f'{side}{rot}'] = dict(
                pads=[[mm(p.GetPosition().x), mm(p.GetPosition().y)] for p in f.Pads()],
                box=[mm(r.GetX()), mm(r.GetY()), mm(r.GetX() + r.GetWidth()), mm(r.GetY() + r.GetHeight())])
    # 還原（不存檔，只為了下個元件不受影響）
    model['parts'].append(part)
for h in model['parts']:
    pass
nonright = [p['ref'] for p in model['parts'] if p['orig'][3] % 90]
print('parts', len(model['parts']), 'corner_r', radius, 'non-90deg:', nonright)
json.dump(model, open(os.path.join(HERE, 'model.json'), 'w'))
