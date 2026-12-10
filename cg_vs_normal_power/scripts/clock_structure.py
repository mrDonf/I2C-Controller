#!/usr/bin/env python3
"""Clock-network structure of the routed netlists (6_final_pwr.v + 6_final.spef).

Walks the clock from the PCLK port through clock buffers / inverters:
  - free-running part: PCLK and every net reached without passing an ICG
  - each ICG: the flip-flops behind it (through the gated-clock buffers),
    attributed to the module (first hierarchy level of the flip-flop name)
  - ungated flip-flops: clock pin on the free-running part
Switched capacitance of the free-running part = SPEF wire capacitance of its
nets + Liberty pin capacitance of the pins on them (sky130_fd_sc_hd TT 25 C 1v80).
  python3 clock_structure.py            (paths relative to the PD root)
"""
import collections
import os
import re

PD = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
BUILDS = [('Normal', 'Normal_I2C/pd/results/f50'), ('cg_rtl row0', 'cg_rtl/pd/results/f50'),
          ('cg_rtl row1', 'cg_rtl/pd/results/row1')]
PIN_CAP = {'dfrtp': 1.788e-3, 'dfxtp': 1.794e-3, 'dfstp': 1.793e-3, 'dlclkp': 4.151e-3,
           'clkbuf_2': 2.180e-3, 'clkbuf_4': 2.106e-3, 'clkbuf_8': 3.917e-3, 'clkbuf_16': 7.397e-3}
V, F = 1.8, 50e6


def pin_cap(cell):
    return next((v for k, v in PIN_CAP.items() if k in cell), 2.0e-3)


def module(inst):
    n = inst.lstrip('\\').split('$')[0]
    return n.split('.')[0] if '.' in n else '(top)'


def analyse(res):
    src = open(os.path.join(res, '6_final_pwr.v')).read()
    loads = collections.defaultdict(list)          # net -> [(kind, cell, inst, out net)]
    for cell, inst, body in re.findall(r'(sky130_fd_sc_hd__\w+)\s+(\S+)\s*\((.*?)\);', src, re.S):
        pins = dict((p, n.strip()) for p, n in re.findall(r'\.(\w+)\(([^)]*)\)', body))
        if 'dlclkp' in cell:
            loads[pins['CLK']].append(('ICG', cell, inst, pins['GCLK']))
        elif re.match(r'sky130_fd_sc_hd__(clkbuf|buf|dlygate|clkdlybuf)', cell) and 'X' in pins:
            loads[pins['A']].append(('BUF', cell, inst, pins['X']))
        elif re.match(r'sky130_fd_sc_hd__(clkinv|inv)', cell) and 'Y' in pins:
            loads[pins['A']].append(('BUF', cell, inst, pins['Y']))
        elif '__df' in cell and 'CLK' in pins:
            loads[pins['CLK']].append(('FF', cell, inst, None))
    r = dict(free_nets=set(), gated_nets=set(), free_buf=0, pin_free=0.0, icg=[], ung=collections.Counter())

    def walk(net, grp):
        (r['gated_nets'] if grp is not None else r['free_nets']).add(net)
        for kind, cell, inst, out in loads.get(net, []):
            if grp is None:
                r['pin_free'] += pin_cap(cell)
            if kind == 'BUF':
                r['free_buf'] += grp is None
                walk(out, grp)
            elif kind == 'ICG':
                g = collections.Counter()
                r['icg'].append(g)
                walk(out, g)
            elif grp is None:
                r['ung'][module(inst)] += 1
            else:
                grp[module(inst)] += 1
    walk('PCLK', None)
    sp = open(os.path.join(res, '6_final.spef')).read()
    names = {'*' + i: n.replace('\\', '') for i, n in re.findall(r'^\*(\d+)\s+(\S+)\s*$', sp.split('*PORTS')[0], re.M)}
    wire = {names.get(k, k).replace('\\', ''): float(c) for k, c in re.findall(r'^\*D_NET\s+(\S+)\s+(\S+)', sp, re.M)}
    r['wire_free'] = sum(wire.get(n.replace('\\', ''), 0.0) for n in r['free_nets'])
    r['wire_gated'] = sum(wire.get(n.replace('\\', ''), 0.0) for n in r['gated_nets'])
    return r


rows = []
for name, d in BUILDS:
    r = analyse(os.path.join(PD, d, 'results'))
    fifo = [g for g in r['icg'] if g and g.most_common(1)[0][0].endswith('_fifo')]
    other = [g for g in r['icg'] if g not in fifo]
    sizes = sorted(sum(g.values()) for g in other)
    ung = sum(r['ung'].values())
    cap = r['wire_free'] + r['pin_free']
    rows.append((name, [r['free_buf'], len(r['icg']), len(fifo), len(other), sum(sizes),
                        sizes[len(sizes) // 2], ung, ung + len(r['icg']),
                        f"{r['wire_free']:.2f}", f"{r['pin_free']:.2f}", f"{cap:.2f}",
                        f"{cap * 1e-12 * V * V * F * 1e6:.0f}", f"{r['wire_gated']:.2f}"],
                 dict(sorted(r['ung'].items()))))
lab = ['free-running clock buffers', 'ICGs', '  FIFO (rows + pointers)', '  other', 'flip-flops behind other ICGs',
       'median flip-flops per other ICG', 'ungated flip-flops', 'free-running sinks (ICGs + ungated FFs)',
       'free-running wire cap (pF, SPEF)', 'free-running pin cap (pF, Liberty)', 'free-running switched cap (pF)',
       'C*V^2*f at 50 MHz, 1.8 V (uW)', 'gated clock wire cap (pF)']
print('| | ' + ' | '.join(n for n, _, _ in rows) + ' |')
print('|---|' + '---:|' * len(rows))
for i, l in enumerate(lab):
    print(f'| {l} | ' + ' | '.join(str(v[i]) for _, v, _ in rows) + ' |')
print()
for n, _, u in rows:
    print(f'ungated flip-flops per module, {n}: {u}')
