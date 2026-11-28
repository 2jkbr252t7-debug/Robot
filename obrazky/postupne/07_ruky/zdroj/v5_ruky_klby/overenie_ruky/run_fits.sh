#!/bin/bash
# verifier: compact stack (fit_c.py, all layouts) + R3 fit.py (M1, M2b) for every variants_c arm
cd /tmp/claude-0/gapwf/fin/R5/overenie_ruky
P=/opt/venv/cad/bin/python
VC=/tmp/claude-0/gapwf/fin/R5/tvar/variants_c.py
for v in P B1 N1 N2 N3 N4 X1; do
  dx=$($P -B -c "import sys; sys.path.insert(0,'/tmp/claude-0/gapwf/fin/R5/tvar'); import variants_c as V; print(V.arm_dx('$v'))")
  (cd /tmp/claude-0/gapwf/fin/R5/mech && nice -n 5 $P -B fit_c.py $VC $v all --dx $dx --quiet --json /tmp/claude-0/gapwf/fin/R5/overenie_ruky/out/fitc_$v.json)
  (cd /tmp/claude-0/gapwf/fin/R3/mech && nice -n 5 $P -B fit.py $VC $v M1,M2b --dx $dx --quiet --json /tmp/claude-0/gapwf/fin/R5/overenie_ruky/out/fitm_$v.json)
done
echo DONE
