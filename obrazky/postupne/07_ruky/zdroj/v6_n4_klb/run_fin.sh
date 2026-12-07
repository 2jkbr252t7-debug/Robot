#!/bin/bash
cd /home/user/Robot/obrazky/postupne/07_ruky/zdroj/v6_n4_klb
B="/opt/venv/bl/bin/python -B scene6.py --"
O=/tmp/claude-0/work/n4/fin
echo "start $(date +%T)"
for v in K0 J1a J1b; do
$B --shots d1_spredu,d2_sikmo,d3_zboku,d4_zozadu,d5_hore,d6_rez --vids $v --res 1000 --samples 32 --out $O 2>&1 | grep -E "SHOT|rror|Trace"
done
for v in K0 J1a J1b; do
$B --shots r1_spredu,r2_zozadu,r3_zlava,r4_sprava,r5_zhora,r6_sikmo_vlavo,r7_sikmo_vpravo,r8_sikmo_zozadu --vids $v --res 1200 --samples 32 --out $O 2>&1 | grep -E "SHOT|rror|Trace"
$B --shots r9_r01 --vids $v --res 1200 --samples 48 --out $O 2>&1 | grep -E "SHOT|rror|Trace"
done
echo "ALL DONE $(date +%T)"
