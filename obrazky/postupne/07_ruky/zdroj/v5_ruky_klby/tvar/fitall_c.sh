#!/bin/bash
# usage: fitall_c.sh v1 v2 ...  -> out/fit_<v>.json (options M1 + M2b, arm dx = variants_c.arm_dx(v)) + summary lines
cd /tmp/claude-0/gapwf/fin/R5/tvar
for v in "$@"; do
  dx=$(/opt/venv/cad/bin/python -B -c "import variants_c as V; print(V.arm_dx('$v'))")
  nice -n 5 /opt/venv/cad/bin/python -B /tmp/claude-0/gapwf/fin/R3/mech/fit.py variants_c.py $v M1,M2b --dx $dx --json out/fit_$v.json --quiet
  /opt/venv/cad/bin/python -B -c "
import json; R=json.load(open('out/fit_$v.json'))
for r in R:
    p=r['parts']; lo=sorted(((q['margin_out'],k) for k,q in p.items()))[:2]; li=sorted(((q['margin_in'],k) for k,q in p.items()))[:1]
    d=p['DRV_unasac']
    print('$v', r['option'], 'fits', r['fits'], 'T %.2f'%r['thickness'], '| DRV wall out %.2f in %.2f'%(d['wall_out'],d['wall_in']), '| worst out', lo, '| worst in', li, '| pts outside', sum(q['points_outside'] for q in p.values()))
"
done
