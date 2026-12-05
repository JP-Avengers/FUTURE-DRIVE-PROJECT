#!/bin/bash
# 12.06 고정 시나리오 60회 — eval/XM_HARNESS.md 7절 D 11.17 안(파인튜닝 24 · 제로샷 24 · Nav2 12, 칸 8 × 반복 3).
# 순서: 반복마다 칸 8개를 E6 → 제로샷 번갈아, 그 뒤 Nav2(반복 1 = 8칸, 반복 2 = 장애물 4칸, 반복 3 = 없음 — cell_level.py 구성 확인과 같음).
# 다시 돌리기 없음. 준비 실패 재시도는 xm_batch.sh · scenario_batch.sh 안의 규칙 그대로.
CD1=$HOME/Capstone_Design_1; cd $CD1; W=$CD1/logs/cl60_1206
REV_WANT=dd59e1a27704a005b612e21b3090673605a4b741
PY=$HOME/xmobility_test/venv/bin/python
free() { grep -q "^ALL_DONE" logs/v09_obs_1205/chain2.log && ! tmux has-session -t "=fdsim" 2>/dev/null && ! tmux has-session -t "=v09vid2" 2>/dev/null && [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; }
echo "WAIT $(date '+%F %T') — 다른 세션의 v0.9 묶음(logs/v09_obs_1205/chain2.sh)이 끝나기를 기다림"
while :; do if free; then sleep 90; free && break; fi; sleep 20; done
git merge --ff-only $REV_WANT > $W/merge.log 2>&1 || { echo "MERGE_FAIL $(tail -2 $W/merge.log | tr '\n' ' ')"; exit 1; }
git diff --quiet HEAD || { echo "DIRTY_ABORT"; git status --porcelain | head; exit 1; }
echo "START $(date '+%F %T') rev=$(git rev-parse --short=12 HEAD) untracked=[$(git status --porcelain | wc -l)]"
E6=data/checkpoints/xm_ft_v1.5_aw30_exec_e6/checkpoints/xm_ft_v1.5_aw30_exec_e6_e5.ckpt
ZS=$HOME/xmobility_test/ckpt/x_mobility-nav2-semantic_action_path.ckpt
echo "CKPT e6=$(sha256sum $E6 | cut -c1-12) zs=$(sha256sum $ZS | cut -c1-12)"
FT_OUT=data/eval/1206_cl60_ft; ZS_OUT=data/eval/1206_cl60_zs; NV_OUT=data/eval/1206_cl60_nav2; AN=data/eval/1206_cl60_analysis
S=eval/scenarios
CELLS=($S/parking_r3_straight_south.yaml $S/parking_r3_curve_se_ccw.yaml $S/parking_r3_lap.yaml:cw $S/parking_r3_lap.yaml:ccw
       $S/parking_r3_obs_demo.yaml:cw $S/parking_r3_obs_demo.yaml:ccw $S/parking_r3_obs_slalom.yaml:cw $S/parking_r3_obs_cones.yaml:ccw)
OBS=("${CELLS[@]:4}")
run_ft() { FD_CKPT=$E6 FD_MODEL_VERSION=xm_ft_v1.5_aw30_exec_e6 FD_XM_ARGS="--node-param prev_action_mode:=clamped" FD_SEEDS="$1" FD_OUT=$FT_OUT eval/xm_batch.sh "$2" >> $W/batch_ft.log 2>&1; }
run_zs() { FD_CKPT=$ZS FD_METHOD=xmobility_zeroshot FD_SEEDS="$1" FD_OUT=$ZS_OUT eval/xm_batch.sh "$2" >> $W/batch_zs.log 2>&1; }
run_nav2() { r=$1; shift; D=logs/nav2/cl60_1206_r$r
  FD_OUT=$D sim/nav2/scenario_batch.sh "$@" >> $W/batch_nav2.log 2>&1
  mkdir -p $NV_OUT/runs
  for it in "$@"; do f=${it%%:*}; dir=""; [ "$f" != "$it" ] && dir=${it##*:}; n=$(basename $f .yaml); tag=$n${dir:+_$dir}
    [ -f $D/$tag.json ] || { echo "NAV2_NO_JSON $tag r$r"; continue; }
    python3 eval/xm_route.py --rejudge $D/$tag.json --scenario $f ${dir:+--direction $dir} --method nav2 --seed $r \
      --model-version nav2@4a033703b1df --localization amcl --nav2-map "v0.8 r3 v1" --note "cl60 12.06 반복 $r" \
      --out $NV_OUT/runs/${tag}_s$r.json --csv $NV_OUT/results.csv >> $W/rejudge.log 2>&1 || echo "NAV2_REJUDGE_RC $? $tag r$r"
  done; }
for r in 1 2 3; do
  echo "REP$r START $(date +%T)"
  for c in "${CELLS[@]}"; do
    run_ft $r "$c"; echo "  ft $c r$r $(date +%T)"
    run_zs $r "$c"; echo "  zs $c r$r $(date +%T)"
  done
  [ $r = 1 ] && { run_nav2 1 "${CELLS[@]}"; echo "  nav2 r1 $(date +%T)"; }
  [ $r = 2 ] && { run_nav2 2 "${OBS[@]}"; echo "  nav2 r2 $(date +%T)"; }
  python3 $W/agg.py $FT_OUT/results.csv $ZS_OUT/results.csv $NV_OUT/results.csv > $W/agg_rep$r.txt 2>&1
  echo "REP${r}_DONE $(date '+%F %T') rev=$(git rev-parse --short=12 HEAD) dirty=[$(git diff --quiet HEAD && echo 0 || echo 1)]"
done
mkdir -p $AN
$PY -I eval/analyze_runs.py $FT_OUT/results.csv $ZS_OUT/results.csv $NV_OUT/results.csv --out $AN --expect-n 60 --ref nav2 > $W/analyze.log 2>&1
$PY -I e2e/results/closed_loop_60/cell_level.py $FT_OUT/results.csv $ZS_OUT/results.csv $NV_OUT/results.csv -o $AN/cell_level.md > $W/cell_level.log 2>&1
echo "ALL60_DONE $(date '+%F %T') $(grep -E '^ANALYZE_RUNS' $W/analyze.log | tail -1)"
