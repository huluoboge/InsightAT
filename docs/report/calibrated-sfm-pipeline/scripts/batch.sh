#!/usr/bin/env bash
cd /home/recon/Git/04jones/insightat-branches/feature-fisheye/pipeline-strategy-20261227
while ! grep -q '^EXIT:' pilot.log; do sleep 2; done
python3 run.py \
 tumvi-mixed:calibrated \
 tumvi-room1-wide:calibrated \
 tumvi-room1:calibrated \
 euroc-v1-01:calibrated \
 eth3d-office:baseline \
 eth3d-office:default \
 eth3d-office:default-record \
 eth3d-office:default-reregister \
 eth3d-office:default-refine \
 eth3d-office:calibrated-off \
 eth3d-office:calibrated-cpu \
 eth3d-office:calibrated-legacy-cuda \
 euroc-v1-01:baseline \
 euroc-v1-01:default \
 euroc-v1-01:default-on \
 euroc-v1-01:calibrated-off \
 tumvi-room1:baseline-fisheye \
 tumvi-room1:legacy-fisheye \
 tumvi-room1:calibrated-off \
 tumvi-room1-wide:calibrated-off \
 tumvi-room1-wide:calibrated-cpu \
 tumvi-mixed:calibrated-off \
 tumvi-mixed:calibrated-cpu
echo EXIT:$?
