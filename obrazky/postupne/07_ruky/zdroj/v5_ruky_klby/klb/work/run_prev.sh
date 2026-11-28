#!/bin/bash
# R5/klb preview renders (500 px / 16 samples, 2 threads): all joints on B1 and the round stand-in R
cd /tmp/claude-0/gapwf/fin/R5/klb/work
B="/opt/venv/bl/bin/python -B scene_klb5.py --"
O=../prev/p500
J=K0,J1,J2,J3,J4,J5
echo "=== start $(date +%T)"
$B --shot kfront --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot kp34   --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot kp34r  --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot kside  --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot r01 --deg 0 --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot front  --arms B1,R --joints $J --res 500 --samples 16 --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
echo "ALL DONE $(date +%T)"
