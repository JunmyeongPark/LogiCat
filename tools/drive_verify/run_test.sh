#!/usr/bin/env bash
# One floor test with a rosbag: run_test.sh <tag> <track_goal_cli args...>
#   run_test.sh s3a_spin_p90_2 spin 1.5708 --timeout 30
# Data: evidence/<today>/data/<time>_<cmd>_<tag>/ and evidence/<today>/data/bags/<tag>/
set -u
tag=$1; shift
here=$(cd "$(dirname "$0")" && pwd)
bags=$here/evidence/$(date +%F)/data/bags
[ -e "$bags/$tag" ] && { echo "bag $bags/$tag already exists: use a new tag"; exit 1; }  # 12-10: a reused tag lost the bag of s4_v15_nav_start_2
mkdir -p "$bags"
ros2 bag record -o "$bags/$tag" --topics /tf /tf_static /track/goal /track/status /cmd_vel_smoothed /cmd_vel \
  /odom /odom_imu /amcl_pose /scan_filtered > "$bags/$tag.log" 2>&1 &
bag=$!
sleep 3
python3 "$here/track_goal_cli.py" "$@" --tag "$tag"
kill -TERM $bag; wait $bag  # TERM: a background job in a script ignores INT
ros2 bag info "$bags/$tag" 2>/dev/null | grep -E "Duration|Messages" || { echo "bag failed:"; tail -3 "$bags/$tag.log"; }
# independent angle/shift check: match the still scans at the start and end of the bag (robot not moving there)
run=$(ls -d "$here/evidence/$(date +%F)/data/"*_"$tag" 2>/dev/null | tail -1)
# start guess for ICP = TF move in the start frame (ICP then fits the scans on its own)
guess=$(python3 -c "import csv,math,sys; r=list(csv.DictReader(open(sys.argv[1]))); a,b=r[0],r[-1]; y=float(a['yaw']); dx,dy=float(b['x'])-float(a['x']),float(b['y'])-float(a['y']); print(f'{dx*math.cos(y)+dy*math.sin(y):.3f} {-dx*math.sin(y)+dy*math.cos(y):.3f}')" "$run/pose.csv" 2>/dev/null)
[ -n "$run" ] && python3 "$here/lidar_angle.py" bag "$bags/$tag" ${guess:+--init-shift $guess} --out "$run/lidar_angle.txt" 2>/dev/null
