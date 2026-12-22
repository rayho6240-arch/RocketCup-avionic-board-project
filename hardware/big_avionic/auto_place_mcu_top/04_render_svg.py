"""placement.json → placement.svg（色塊 = 元件 courtyard，藍=正面 橘=背面；紅框=磁力計約束源；橫線=飛線）"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
M = json.load(open(os.path.join(HERE, 'model.json'))); PL = json.load(open(os.path.join(HERE, sys.argv[1] if len(sys.argv) > 1 else 'placement.json')))
P = {p['ref']: p for p in M['parts']}; X0, Y0, W, H = M['outline']; S = 14
out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W*S+40}" height="{H*S+40}" font-family="Helvetica">',
       f'<rect width="100%" height="100%" fill="#fff"/><g transform="translate(20,20)">',
       f'<rect x="0" y="0" width="{W*S}" height="{H*S}" rx="{M["corner_r"]*S}" fill="#f3f7f3" stroke="#222" stroke-width="2"/>']
pos = {}
for q in PL['parts']:
    p = P[q['ref']]; st = p['states'][f"{q['side']}{q['rot']}"]; b = st['box']
    pos[q['ref']] = [(q['x'] + a - X0, q['y'] + c - Y0) for a, c in st['pads']]
    col = '#4a7bd0' if q['side'] == 'F' else '#e0902c'
    if p['ref'].startswith('H'): col = '#999'
    if 'MMC5983' in p['value']: col = '#2ca02c'
    if 'NEO' in p['value']: col = '#9467bd'
    if 'Buzzer' in p['value']: col = '#d62728'
    op = '0.55' if p['through'] or q['side'] == 'F' else '0.5'
    x0, y0 = (q['x'] + b[0] - X0) * S, (q['y'] + b[1] - Y0) * S; w, h = (b[2] - b[0]) * S, (b[3] - b[1]) * S
    out.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{col}" fill-opacity="{op}" stroke="{col}" stroke-width="1"/>')
    if w > 22 or h > 22 or p['ref'][0] in 'UJYB':
        out.append(f'<text x="{x0+w/2:.1f}" y="{y0+h/2+4:.1f}" font-size="{11 if w>40 else 9}" text-anchor="middle" fill="#000">{q["ref"]}</text>')
out.append('</g></svg>')
open(os.path.join(HERE, sys.argv[2] if len(sys.argv) > 2 else 'placement.svg'), 'w').write('\n'.join(out)); print('ok')
