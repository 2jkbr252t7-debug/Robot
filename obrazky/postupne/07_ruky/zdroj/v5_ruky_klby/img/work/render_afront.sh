#!/bin/bash
cd /tmp/claude-0/gapwf/fin/R5/img/work
while pgrep -f render_final.sh > /dev/null; do sleep 5; done
B="/opt/venv/bl/bin/python -B scene_r5.py --"
O=${O:-r}
V=${V:-P,B1,N1,N2,N3,N4}
echo "=== start $(date +%T)"
$B --shot afront --vids $V --joint v3 --res 560 --samples 40 --exposure -0.3 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
echo "ALL DONE $(date +%T)"
