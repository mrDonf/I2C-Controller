# Per-ICG clock-enable duty from a tb_power VCD (GCLK rising edges / PCLK edges per phase).
#   python3 icg_duty.py <6_final_pwr.v> <tb_power.vcd> <phases.txt>  > table.md
# Run in WSL next to the VCD (~/pd_runs/<run>/power_tb_f50/).
import re, sys, collections
net, vcd, phf = sys.argv[1:4]
src=open(net).read()
insts=re.findall(r'(sky130_fd_sc_hd__\w+)\s+(\S+)\s*\((.*?)\);', src, re.S)
loads=collections.defaultdict(list)
for cell,inst,body in insts:
    pins=dict((q,n.strip()) for q,n in re.findall(r'\.(\w+)\(([^)]*)\)',body))
    if 'dlclkp' in cell: loads[pins['CLK']].append(('ICG',inst,pins['GCLK'],pins['GATE']))
    elif re.match(r'sky130_fd_sc_hd__(clkbuf|buf|clkinv|inv|dlygate)',cell) and ('X' in pins or 'Y' in pins): loads[pins['A']].append(('BUF',inst,pins.get('X',pins.get('Y')),None))
    elif '__df' in cell and 'CLK' in pins: loads[pins['CLK']].append(('FF',inst,None,None))
grp={}
def walk(n,g):
    for k,i,o,gate in loads.get(n,[]):
        if k=='BUF': walk(o,g)
        elif k=='ICG':
            c=collections.Counter(); grp[i.lstrip('\\')]=(gate.lstrip('\\'),c); walk(o,c)
        elif g is not None: g[re.sub(r'\[\d+\]','',i.lstrip('\\').split('$')[0])]+=1
walk('PCLK',None)
phases=[l.split()[:4] for l in open(phf) if not l.startswith('#')]
# VCD: find GCLK ids of ICG scopes
ids={}; scope=[]
f=open(vcd)
for line in f:
    if line.startswith('$scope'):
        scope.append(line.split()[2])
    elif line.startswith('$upscope'):
        scope.pop()
    elif line.startswith('$var'):
        t=line.split()
        if t[4]=='GCLK' and scope:
            nm=scope[-1].lstrip('\\')
            if nm in grp: ids.setdefault(t[3],[]).append(nm)
    elif line.startswith('$enddefinitions'): break
rise=collections.defaultdict(lambda: collections.Counter())  # inst -> phase -> rising edges
pi=0; t=0; cur=None
def phase_of(t):
    for p in phases:
        if int(p[1])<=t<int(p[2]): return p[0]
    return None
val={}
for line in f:
    c=line[0]
    if c=='#':
        t=int(line[1:]); cur=phase_of(t); continue
    if c in '01' and cur:
        i=line[1:].strip()
        if i in ids and c=='1' and val.get(i)!='1':
            for nm in ids[i]: rise[nm][cur]+=1
        if i in ids: val[i]=c
    elif c in '01':
        i=line[1:].strip()
        if i in ids: val[i]=c
edges={p[0]:int(p[3]) for p in phases}
dur={p[0]:(int(p[2])-int(p[1])) for p in phases}
tot_e=sum(edges.values())
out=[]
for nm,(gate,c) in grp.items():
    mods=collections.Counter(n.split('.')[0] if '.' in n else '(top)' for n in c.elements())
    m=mods.most_common(1)[0][0]
    regs=', '.join(k.split('.')[-1] for k,_ in c.most_common(3))
    r=rise[nm]
    d=lambda p: 100.0*r[p]/edges[p] if edges.get(p) else 0
    out.append((m,sum(c.values()),regs,100.0*sum(r.values())/tot_e,d('en_idle'),d('ctrl_wr_fm'),d('tgt_wr'),d('apb_poll')))
print('| module | FFs | registers | whole TB % | en_idle % | ctrl_wr_fm % | tgt_wr % | apb_poll % |')
print('|---|---:|---|---:|---:|---:|---:|---:|')
for o in sorted(out):
    print(f'| {o[0]} | {o[1]} | {o[2]} | ' + ' | '.join(f'{x:.2f}' for x in o[3:]) + ' |')
