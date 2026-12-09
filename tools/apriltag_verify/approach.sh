# Approach the tag in 0.2 m steps; at each stop measure in both poses, then turn so the tag sits ~15 deg left
# of the optical axis (inside the unmasked left half). Stops when the tag is < 0.7 m away, lost twice,
# or total travel reaches MAX_TRAVEL (cable length).
MAX_TRAVEL=${1:-1.4}; travel=0; miss=0; k=0
while :; do
  echo "== stop $k (travel $travel m)"
  bash pose.sh up || exit 1
  u=$(timeout 90 python3 stop_measure.py --label app_up$k --shots 1 2>&1 | grep shot); echo "UP  : $u"
  x=$(python3 far_check.py $(ls -td 2026-12-09/17*/ | head -1) | head -1); echo "UPx2: $x"
  bash pose.sh look || exit 1
  l=$(timeout 90 python3 stop_measure.py --label app_look$k --shots 1 2>&1 | grep shot); echo "LOOK: $l"
  a=$(echo "$x" | grep -o 'angle [-+0-9.]*' | awk '{print $2}')
  # fallback: native detection bearing (base frame, + = left) ~ minus the camera angle
  [ -z "$a" ] && b=$(echo "$u $l" | grep -o 'bearing [-+0-9.]*' | head -1 | awk '{print $2}') && [ -n "$b" ] && a=$(python3 -c "print(-($b))")
  r=$(echo "$u $l $x" | grep -o 'range [0-9.]*' | awk '{print $2}' | sort -n | head -1)
  if [ -z "$a" ]; then miss=$((miss+1)); [ $miss -ge 2 ] && { echo "tag lost twice, stop"; break; }; else miss=0; fi
  [ -n "$r" ] && python3 -c "import sys; sys.exit(0 if $r<0.70 else 1)" && { echo "close ($r m), stop"; break; }
  python3 -c "import sys; sys.exit(0 if $travel+0.2<=$MAX_TRAVEL+1e-6 else 1)" || { echo "travel limit $MAX_TRAVEL m, stop"; break; }
  if [ -n "$a" ]; then t=$(python3 -c "print(round(-($a)-15,1))"); python3 -c "import sys; sys.exit(0 if abs($t)>=3 else 1)" && timeout 30 python3 move.py --turn $t 2>&1 | tail -1; fi
  timeout 40 python3 move.py --fwd 0.20 2>&1 | tail -1 | grep -q moved || { echo "move failed/stopped"; break; }
  travel=$(python3 -c "print(round($travel+0.2,2))"); k=$((k+1))
done
