#!/usr/bin/env python3
"""Reproduce initialization from the later part of the sequence with small angles."""
import incremental

H = incremental.F / 'runs/tumvi-mixed/fixed--calibrated/work'
options = {'--init-min-inliers': 60, '--init-max-forward-motion': .99,
           '--init-min-angle-deg': 1, '--init-min-median-angle-deg': 2}
incremental.run('late-init-low-angle', H, dict(options, **{'--initial-pair': '2,27'}))
incremental.run('late-pinhole-init-low-angle', H, dict(options, **{'--initial-pair': '34,26'}))
