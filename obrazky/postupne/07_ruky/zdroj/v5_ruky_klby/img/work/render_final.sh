#!/bin/bash
# R5 renders for the arm-shape sheet (columns P, B1, N1..N4): <= 1400 px, 40 samples, 3 threads
cd /tmp/claude-0/gapwf/fin/R5/img/work
B="/opt/venv/bl/bin/python -B scene_r5.py --"
O=${O:-r}
V=${V:-P,B1,N1,N2,N3,N4}
echo "=== start $(date +%T)"
$B --shot front --base 1 --tag w --vids $V --joint v3 --res 800 --samples 40 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot armlook --vids $V --ppm 10 --samples 40 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot hero --vids $V --joint v3 --res 800 --samples 40 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot r01 --vids $V --joint v3 --deg 0 --pan 15 --res 900 --samples 40 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
echo "ALL DONE $(date +%T)"
