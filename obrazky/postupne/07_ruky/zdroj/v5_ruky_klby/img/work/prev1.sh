#!/bin/bash
# R5 previews (500 px / 16 samples, 3 threads): front (whole robot), hero (left arm 90), armlook (ppm 6)
cd /tmp/claude-0/gapwf/fin/R5/img/work
B="/opt/venv/bl/bin/python -B scene_r5.py --"
O=${O:-prev1}
V=${V:-P,B1,N1,N2,N3,N4,N5}
echo "=== start $(date +%T)"
$B --shot front --base 1 --tag w --vids $V --joint v3 --res 500 --samples 16 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot armlook --vids $V --ppm 6 --samples 16 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot hero --vids $V --joint v3 --res 500 --samples 16 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
echo "ALL DONE $(date +%T)"
