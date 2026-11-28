#!/bin/bash
# fit table: R3 variants (0 A B C), R4 variants (B0 B1 B2 B3), round stand-ins
cd /tmp/claude-0/gapwf/fin/R5/mech
P=/opt/venv/cad/bin/python
for v in 0 A B C; do $P -B fit_c.py /tmp/claude-0/gapwf/fin/R3/tvar/variants.py $v all --quiet --json out/fit_R3_$v.json; done
for v in B0 B1 B2 B3; do $P -B fit_c.py /tmp/claude-0/gapwf/fin/R4/tvar/variants_b.py $v all --quiet --json out/fit_R4_$v.json; done
for v in R16x24 R17x24 R18x24 R17x26 R18x26 R19x26 R20x28; do $P -B fit_c.py standin_round.py $v all --quiet --json out/fit_SI_$v.json; done
echo DONE
