#!/bin/bash
# Headless LAMM demo. Expects the test data (docker/fetch_test_data.py output, test_data/) mounted at /data.
#  part "merge": multi-session map merging (btc_loop/rgb_multi_mapping) of the KITTI00 sessions 0..N-1,
#                then ATE vs. KITTI00 ground truth (docker/eval_merge.py).
#  part "mdet":  bidirectional M-detector moving-object removal on the HeLiPR sample.
# Env: DEMO_PARTS="merge mdet" (default), DATA=/data, ROS_DOMAIN_ID (master port 11300+ID).
set -u
source /root/catkin_ws/devel/setup.bash
DATA=${DATA:-/data}
PARTS=${DEMO_PARTS:-"merge mdet"}
PORT=$((11300 + ${ROS_DOMAIN_ID:-215}))
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOME=/tmp/ros
PKG=/root/catkin_ws/src/LAMM
OK=1; SUMMARY=()

if [[ " $PARTS " == *" merge "* ]]; then
  N=0; while [ -f "$DATA/$N.txt" ] && [ -d "$DATA/$N" ]; do N=$((N+1)); done
  if [ "$N" -lt 2 ]; then echo "[demo] merge: need >= 2 sessions in $DATA"; OK=0; else
    STEP=1
    [ -f "$DATA/0.idx" ] && STEP=$(awk 'NR==1{a=$1} NR==2{print $1-a; exit}' "$DATA/0.idx")
    # keyframe-count thresholds scaled with the scan subsampling step (100 / 50 keyframes at full rate)
    SKIP=$(( (100 + STEP - 1) / STEP )); FNT=$(( (50 + STEP - 1) / STEP ))
    CFG=/tmp/config_velo_kitti_fine.yaml
    sed "s/^skip_near_num: .*/skip_near_num: $SKIP/" $PKG/btc_test-master/config/config_velo_kitti_fine.yaml > $CFG
    mkdir -p "$DATA/pose_correct"; rm -f "$DATA"/pose_correct/*.txt
    echo "[demo] merge: $N sessions, subsampling step $STEP (skip_near_num=$SKIP, frame_num_threshold=$FNT)"
    T0=$(date +%s)
    roslaunch -p $PORT /root/demo/demo_merge.launch root_dir:=$DATA/ setting_path:=$CFG data_num:=$N \
        frame_num_threshold:=$FNT 2>&1 | tee /tmp/merge.log | grep -E "Sucessfully load|detect time|loop filter time|pgo time|all time|ERROR|rror" 
    T1=$(date +%s)
    echo "[demo] merge: wall time $((T1-T0)) s"
    grep "between" "$DATA/pose_correct/multi_graph.txt" 2>/dev/null | \
      awk '{split($2,a,"between"); if (a[1]!=$3) inter++; else intra++} END{printf "[demo] merge: loop constraints added: inter-session %d, intra-session %d\n", inter, intra}' | tee /tmp/loops.txt
    cat "$DATA/pose_correct/time.txt" 2>/dev/null | sed 's/^/[demo] time.txt: /'
    if [ -s "$DATA/pose_correct/$((N-1)).txt" ]; then
      python3 /root/demo/eval_merge.py "$DATA" $PKG/btc_test-master/gt/kitti_00.txt --sessions $N | tee /tmp/eval.txt
      read M U < <(awk '/^MERGE_ATE/{print $2, $4}' /tmp/eval.txt)
      INTER=$(awk '{print $7}' /tmp/loops.txt | tr -d ,)
      if python3 -c "import sys; m,u=$M,$U; sys.exit(0 if m < 10 and m < u/10 else 1)" && [ "${INTER:-0}" -gt 0 ]; then
        SUMMARY+=("merge: PASS (ATE ${M} m merged vs ${U} m unmerged, ${INTER} inter-session loop constraints)")
      else SUMMARY+=("merge: FAIL (ATE ${M} m merged vs ${U} m unmerged, ${INTER:-0} inter-session loops)"); OK=0; fi
    else SUMMARY+=("merge: FAIL (no merged pose output)"); OK=0; tail -20 /tmp/merge.log; fi
  fi
fi

if [[ " $PARTS " == *" mdet "* ]]; then
  MD=$DATA/M-Detector
  if [ ! -f "$MD/pose.txt" ]; then echo "[demo] mdet: no $MD/pose.txt"; OK=0; else
    mkdir -p "$MD/once_save" "$MD/twice_save"; rm -f "$MD"/once_save/* "$MD"/twice_save/*
    NIN=$(wc -l < "$MD/pose.txt")
    T0=$(date +%s)
    roslaunch -p $PORT /root/demo/demo_mdet.launch load_dir:=$MD/ > /tmp/mdet.log 2>&1
    T1=$(date +%s)
    echo "[demo] mdet: wall time $((T1-T0)) s"
    grep -E "^\[ONCE\]|^\[TWICE\]" /tmp/mdet.log | sed 's/^/[demo] mdet: /'
    python3 - "$MD" "$NIN" <<'PY' | tee /tmp/mdet_eval.txt
import os, sys
md, n = sys.argv[1], int(sys.argv[2])
def pts(p):
    with open(p, 'rb') as f:
        for line in f:
            if line.startswith(b'POINTS'): return int(line.split()[1])
    return 0
inp = sum(pts(os.path.join(md, 'pcd', f'{i}.pcd')) for i in range(1, n + 1))
once = [f for f in os.listdir(os.path.join(md, 'once_save')) if f.endswith('.pcd')]
tw = [f for f in os.listdir(os.path.join(md, 'twice_save')) if f[:-4].isdigit()]
ts = os.path.join(md, 'twice_save', 'twice_scan.pcd'); os1 = os.path.join(md, 'twice_save', 'once_scan.pcd')
a = pts(os1) if os.path.exists(os1) else 0; b = pts(ts) if os.path.exists(ts) else 0
print(f"[demo] mdet: {n} input scans, {inp} points; once_save {len(once)} scans, twice_save {len(tw)} scans")
print(f"[demo] mdet: static map after forward pass {a} points, after forward+backward pass {b} points")
print(f"MDET {n} {len(tw)} {a} {b}")
PY
    read _ NN NT A B < <(grep '^MDET' /tmp/mdet_eval.txt)
    if [ "$NT" -ge "$NN" ] && [ "$B" -gt 0 ]; then SUMMARY+=("mdet: PASS ($NT scans filtered, static points: forward $A, bidirectional $B)")
    else SUMMARY+=("mdet: FAIL ($NT/$NN scans, $B static points)"); OK=0; tail -20 /tmp/mdet.log; fi
  fi
fi

for s in "${SUMMARY[@]}"; do echo "[demo] $s"; done
if [ $OK = 1 ] && [ ${#SUMMARY[@]} -gt 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
