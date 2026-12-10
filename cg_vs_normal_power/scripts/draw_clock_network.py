#!/usr/bin/env python3
"""Draw clock_network.svg: structure of the free-running and gated clock
network of Normal and cg_rtl (FIFO_ROW_EN = 1), from the routed netlists.
Numbers: scripts/clock_structure.py (netlists + SPEF) and the en_idle phase of
tb_power (power.tcl).   python3 draw_clock_network.py  -> ../clock_network.svg
"""
import os

W, H = 1200, 790
o = []
add = o.append

STY = """
  .thick { stroke:#000; stroke-width:3.2; fill:none; }
  .thin  { stroke:#000; stroke-width:1.3; fill:none; stroke-dasharray:4 3; }
  .box   { fill:#fff; stroke:#000; stroke-width:1.4; }
  .ff    { fill:#fff; stroke:#000; stroke-width:1.2; }
  .bank  { fill:#fff; stroke:#000; stroke-width:1.2; }
  .panel { fill:none; stroke:#000; stroke-width:1.2; }
  .zone  { fill:none; stroke:#000; stroke-width:1; stroke-dasharray:6 4; }
  .h1 { font-size:22px; font-weight:bold; text-anchor:middle; }
  .h2 { font-size:13.5px; font-style:italic; text-anchor:middle; }
  .pt { font-size:18px; font-weight:bold; text-anchor:middle; }
  .zl { font-size:14px; font-weight:bold; text-anchor:middle; }
  .zs { font-size:12.5px; text-anchor:middle; }
  .ic { font-size:9.5px; font-weight:bold; text-anchor:middle; }
  .mt { font-size:13px; }
  .mh { font-size:13px; font-weight:bold; }
  .mv { font-size:13px; font-weight:bold; text-anchor:end; }
  .lg { font-size:13px; }
  .cn { font-size:13px; font-weight:bold; text-anchor:middle; }
"""


def line(x1, y1, x2, y2, c='thick'):
    add(f'<path class="{c}" d="M{x1},{y1} L{x2},{y2}"/>')


def buf(x, y):                      # clock buffer, pointing down, top at y
    add(f'<path d="M{x-12},{y} L{x+12},{y} L{x},{y+20} z" fill="#000"/>')


def icg(x, y):                      # clock gate, top-centre at (x, y)
    add(f'<rect class="box" x="{x-14}" y="{y}" width="28" height="18"/>')
    add(f'<text class="ic" x="{x}" y="{y+12.5}">ICG</text>')


def ff(x, y, s=13):
    add(f'<rect class="ff" x="{x}" y="{y}" width="{s}" height="{s}"/>')


def callout(x, y, n):
    add(f'<circle cx="{x}" cy="{y}" r="11" fill="#000"/>')
    add(f'<text x="{x}" y="{y+4.5}" font-size="13" font-weight="bold" fill="#fff" text-anchor="middle">{n}</text>')


def panel(x0, title, d, marks):
    add(f'<rect class="panel" x="{x0}" y="92" width="570" height="526"/>')
    add(f'<text class="pt" x="{x0+285}" y="122">{title}</text>')
    # root and free-running tree
    add(f'<text class="mh" x="{x0+285}" y="152" text-anchor="middle">PCLK</text>')
    line(x0+285, 158, x0+285, 166)
    buf(x0+285, 166)
    line(x0+285, 186, x0+285, 200)
    line(x0+95, 200, x0+475, 200)
    zc = (x0+95, x0+285, x0+475)
    for z in zc:
        line(z, 200, z, 210)
        buf(z, 210)
        line(z, 230, z, 244)
    if marks:
        callout(x0+545, 200, 3)
    # zone A: ungated flip-flops on the free-running clock
    za = zc[0]
    n = d['ung_draw']
    xs = [za - (n - 1) * 11 + i * 22 for i in range(n)]
    line(min(xs), 244, max(xs), 244) if n > 1 else None
    for x in xs:
        line(x, 244, x, 262)
        ff(x - 6.5, 262)
    if d['ung_more']:
        add(f'<text class="zs" x="{max(xs)+22}" y="274">…</text>')
    add(f'<text class="zl" x="{za}" y="356">{d["ung"]} flip-flops</text>')
    add(f'<text class="zs" x="{za}" y="374">{d["ung_note"]}</text>')
    if marks:
        callout(za - 72, 270, 1)
    # zone B: gated register groups
    zb = zc[1]
    n, rows, cols = d['grp_draw'], d['grp_rows'], d['grp_cols']
    step = 38 if n > 3 else 50
    xs = [zb - (n - 1) * step / 2 + i * step for i in range(n)]
    line(min(xs), 244, max(xs), 244)
    for x in xs:
        line(x, 244, x, 256)
        icg(x, 256)
        line(x, 274, x, 294, 'thin')
        bw = cols * 8 + 4
        add(f'<rect class="bank" x="{x-bw/2}" y="294" width="{bw}" height="{rows*8+4}"/>')
        for r in range(rows):
            for c in range(cols):
                ff(x - bw / 2 + 2 + c * 8, 296 + r * 8, 6)
    if d['grp_more']:
        add(f'<text class="zs" x="{max(xs)+26}" y="270">…</text>')
    add(f'<text class="zl" x="{zb}" y="356">{d["grp"]} clock gates</text>')
    add(f'<text class="zs" x="{zb}" y="374">{d["grp_ff"]} FFs · {d["grp_med"]} per gate</text>')
    if marks:
        callout(zb - 92, 262, 2)
    # zone C: FIFO storage (same scheme in both, becomes SRAM)
    zcx = zc[2]
    add(f'<rect class="zone" x="{zcx-82}" y="234" width="164" height="172" rx="8"/>')
    xs = [zcx - 50 + i * 38 for i in range(3)]
    line(xs[0], 244, xs[-1], 244)
    for x in xs:
        line(x, 244, x, 256)
        icg(x, 256)
        line(x, 274, x, 294, 'thin')
        add(f'<rect class="bank" x="{x-13}" y="294" width="26" height="9"/>')
    add(f'<text class="zs" x="{xs[-1]+26}" y="270">…</text>')
    add(f'<text class="zl" x="{zcx}" y="356">FIFO storage</text>')
    add(f'<text class="zs" x="{zcx}" y="374">64 row + {d["fifo"] - 64} pointer gates</text>')
    add(f'<text class="zs" x="{zcx}" y="392">same in both → SRAM</text>')
    # metrics
    y = 440
    add(f'<line x1="{x0+30}" y1="{y-22}" x2="{x0+540}" y2="{y-22}" stroke="#000" stroke-width="0.8"/>')
    add(f'<text class="mh" x="{x0+40}" y="{y}">Free-running clock (toggles every cycle)</text>')
    rows_m = [('Clock buffers', d['bufs']), ('Sinks: clock gates + ungated FFs', d['sinks']),
              ('Switched capacitance (wire + pins)', d['cap']), ('Switching power C·V²·f', d['cv2f'])]
    for i, (k, v) in enumerate(rows_m):
        add(f'<text class="mt" x="{x0+40}" y="{y+26+i*22}">{k}</text>')
        add(f'<text class="mv" x="{x0+530}" y="{y+26+i*22}">{v}</text>')
    y2 = y + 26 + 4 * 22 + 18
    add(f'<text class="mh" x="{x0+40}" y="{y2}">Measured clock power, enabled and idle</text>')
    add(f'<text class="mt" x="{x0+40}" y="{y2+24}">clock tree + clock gates + flip-flops</text>')
    add(f'<text class="mv" x="{x0+530}" y="{y2+24}">{d["pclk"]}</text>')


NRM = dict(ung=208, ung_draw=6, ung_more=True, ung_note='no enable: clocked every cycle',
           grp=64, grp_draw=4, grp_rows=1, grp_cols=2, grp_more=True, grp_ff=533, grp_med=8,
           fifo=72, bufs='96', sinks='344', cap='2.91 pF', cv2f='472 µW', pclk='1663 µW')
CGR = dict(ung=6, ung_draw=2, ung_more=False, ung_note='input synchronisers only',
           grp=22, grp_draw=3, grp_rows=3, grp_cols=3, grp_more=False, grp_ff=725, grp_med=17,
           fifo=68, bufs='55', sinks='96', cap='1.34 pF', cv2f='217 µW', pclk='582 µW')

add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="Helvetica, Arial, sans-serif">')
add(f'<style>{STY}</style>')
add(f'<rect width="{W}" height="{H}" fill="#fff"/>')
add(f'<text class="h1" x="{W/2}" y="38">Clock-network structure of the routed designs</text>')
add(f'<text class="h2" x="{W/2}" y="62">sky130hd, PCLK 50 MHz · cg_rtl with FIFO_ROW_EN = 1 '
    '(same FIFO clocking as Normal) · power: tb_power phase en_idle</text>')
panel(20, 'Normal', NRM, False)
panel(610, 'cg_rtl', CGR, True)

# legend
y = 660
line(40, y, 90, y)
add(f'<text class="lg" x="100" y="{y+5}">toggles every cycle</text>')
line(40, y+28, 90, y+28, 'thin')
add(f'<text class="lg" x="100" y="{y+33}">toggles only when the group is enabled</text>')
buf(65, y+48)
add(f'<text class="lg" x="100" y="{y+63}">clock buffer</text>')
icg(65, y+80)
add(f'<text class="lg" x="100" y="{y+94}">clock gate</text>')
ff(240, y+81)
add(f'<text class="lg" x="262" y="{y+94}">flip-flop</text>')

notes = [('Every register has an enable', '208 → 6 flip-flops clocked every cycle'),
         ('Few large register groups', '64 → 22 clock gates outside the FIFO'),
         ('Fewer free-running sinks → smaller tree', '96 → 55 buffers, 2.91 → 1.34 pF switched per cycle')]
add(f'<text class="mh" x="470" y="{y+4}">Differences that reduce clock power</text>')
for i, (a, b) in enumerate(notes):
    yy = y + 30 + i * 30
    callout(482, yy - 4, i + 1)
    add(f'<text class="lg" x="502" y="{yy+1}"><tspan font-weight="bold">{a}</tspan>: {b}</text>')
add('</svg>')

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'clock_network.svg')
open(out, 'w', encoding='utf-8', newline='\n').write('\n'.join(o) + '\n')
print('wrote', os.path.normpath(out))
