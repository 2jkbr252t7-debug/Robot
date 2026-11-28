#!/bin/bash
cd /tmp/claude-0/gapwf/fin/R5/img/work
B="/opt/venv/bl/bin/python -B scene_r5.py --"
O=${O:-prev2}
V=${V:-P,B1,N1,N2,N3,N4,N5}
echo "=== start $(date +%T)"
$B --shot r01 --vids $V --joint v3 --deg 0 --pan 15 --res 560 --samples 16 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot armlook --vids $V --ppm 6 --samples 16 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
echo "ALL DONE $(date +%T)"
