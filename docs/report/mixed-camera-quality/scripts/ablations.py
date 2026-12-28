from incremental import *
H = F / 'runs/tumvi-mixed/fixed--calibrated/work'
run('historical-fixed', H)
run('threshold-20', H, {'--resection-min-inliers': 20})
run('threshold-12', H, {'--resection-min-inliers': 12})
run('threshold-6', H, {'--resection-min-inliers': 6})
run('balanced-init', H, {'--initial-pair': '16,19'})
run('fisheye-init', H, {'--initial-pair': '10,17'})
run('no-logical', H, {'--logical-tracks': None})
run('full-ba', H, {'--skip-2degree-tracks': 0, '--ba-grid-subset': 0})
run('weak-recovery', H, {'--weak-image-recovery': 'weak'})
run('colmap-recovery', H, {'--weak-image-recovery': 'colmap'})
run('late-init', H, {'--initial-pair': '2,27'})
run('late-pinhole-init', H, {'--initial-pair': '34,26'})
