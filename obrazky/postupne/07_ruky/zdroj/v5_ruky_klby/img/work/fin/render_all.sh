#!/bin/bash
# R5 FINAL renders for the three sheets (48 samples, 3 threads, <= 1400 px). Output: r/
cd /tmp/claude-0/gapwf/fin/R5/img/work/fin
B="/opt/venv/bl/bin/python -B scene_fin.py --"
O=${O:-r}; S=${S:-48}
ARMS=P,B1,N1,N2,N3,N4
J=K0,J1,J2,J3,J4,J5
echo "=== start $(date +%T)"
if [ -z "$ONLY" ] || [ "$ONLY" = 1 ]; then
$B --shot fup --base 1 --arms $ARMS --joints K0 --span 170 --res 560 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot hup --base 1 --arms $ARMS --joints K0 --pan 20 --deg 90 --res 560 --aspect 1.0 --tgt 12,-8,-4 --span 196 --dv 0.70,-1.0,0.34 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot armlook --arms $ARMS --ppm 12 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
fi
if [ -z "$ONLY" ] || [ "$ONLY" = 2 ]; then
$B --shot kfront --arms B1 --joints $J --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot kp34   --arms B1 --joints $J --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot kp34r  --arms B1 --joints $J --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot r01 --deg 0 --pan 15 --arms B1 --joints $J --res 440 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
fi
if [ -z "$ONLY" ] || [ "$ONLY" = 3 ]; then
for c in N3:J4 N4:J2 N1:J4+J2; do a=${c%%:*}; j=${c##*:}
$B --shot r01 --tag big --tgt 6,-4,-19 --deg 0 --pan 15 --span 1.16 --arms $a --joints $j --res 1000 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
done
$B --shot front --base 1 --arms N3 --joints J4 --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot front --base 1 --arms N4 --joints J2 --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
$B --shot front --base 1 --arms N1 --joints J4+J2 --res 520 --samples $S --out $O 2>&1 | grep -E "SHOT|rror|Traceback"
fi
echo "ALL DONE $(date +%T)"
