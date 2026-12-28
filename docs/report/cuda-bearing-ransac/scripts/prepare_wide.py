#!/usr/bin/env python3
"""Re-extract TUM-VI room1 features with the fisheye incidence limit set to 110 degrees."""
import shutil
from experiment import *

name = 'tumvi-room1-rear'
src = W/'tumvi-room1-wide'
d = W/name
inp = d/'input'
for part in ['feat', 'match']:
    (inp/part).mkdir(parents=True, exist_ok=True)
(d/'evaluation').mkdir(exist_ok=True)
shutil.copy2(src/'input/images_all.json', inp/'images_all.json')
shutil.copy2(src/'calibration.json', d/'calibration.json')
shutil.copy2(src/'evaluation/ground_truth.json', d/'evaluation/ground_truth.json')
meta = load(src/'dataset.json')
meta.update(name=name, reextracted=True)
save(d/'dataset.json', meta)

run(d/'preprocessing', 'extract', [
    BIN/'isat_extract', '-i', inp/'images_all.json', '--image-list', inp/'images_all.json',
    '-o', inp/'feat', '-n', '15000', '-t', '0.0066999997943639755',
    '--octaves', '-1', '--levels', '3', '--use-pop-sift', '--uint8',
    '--no-store-colors', '-j', str(THREADS)])
run(d/'preprocessing', 'match', [
    BIN/'isat_match', '-i', src/'input/match/pairs_matched.json',
    '-f', inp/'feat', '-o', inp/'match',
    '--output-pairs-json', inp/'match/pairs_matched.json',
    '--image-list', inp/'images_all.json', '--max-features', '-1',
    '-j', str(THREADS), '--use-pop-sift'])
