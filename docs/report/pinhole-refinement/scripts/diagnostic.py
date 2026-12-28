#!/usr/bin/env python3
import re, shlex, subprocess
from supplement import *

D = W/'diagnostic'
D.mkdir(exist_ok=True)

def build():
    repo = B/'InsightAT-pinhole-eval'
    ob = B/'InsightAT/build'
    srcdir = repo/'src/algorithm/modules/sfm'
    s = (srcdir/'fisheye_final_refinement.cpp').read_text()
    log = r'''
    {
      std::vector<double> ha, hb, ca2, cb2;
      int changed = 0;
      for (size_t f = 0; f < feat.size(); ++f) {
        const int a = before.assign[f], b = m.assign[f];
        if (a < 0 || b < 0)
          continue;
        const double ea = capped(model_error(before, static_cast<int>(f),
                                             before.points[static_cast<size_t>(a)].x));
        const double eb = capped(model_error(m, static_cast<int>(f),
                                             m.points[static_cast<size_t>(b)].x));
        if (holdout[f]) {
          ha.push_back(ea);
          hb.push_back(eb);
          if (a != b)
            ++changed;
        } else {
          ca2.push_back(ea);
          cb2.push_back(eb);
        }
      }
      auto mean = [](const std::vector<double>& v) {
        return v.empty() ? 0.0 : std::accumulate(v.begin(), v.end(), 0.0) / v.size();
      };
      auto med = [](std::vector<double> v) {
        if (v.empty())
          return 0.0;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
      };
      int large_before = 0, large_after = 0;
      for (double e : ha)
        large_before += e > 4.0;
      for (double e : hb)
        large_after += e > 4.0;
      report["diagnostic_acceptance"].push_back(
          {{"holdout_count", ha.size()},
           {"holdout_before_mean", mean(ha)},
           {"holdout_after_mean", mean(hb)},
           {"holdout_before_median", med(ha)},
           {"holdout_after_median", med(hb)},
           {"holdout_limit", mean(ha) * 1.10 + 0.10},
           {"holdout_before_gt4", large_before},
           {"holdout_after_gt4", large_after},
           {"holdout_changed_point", changed},
           {"other_count", ca2.size()},
           {"other_before_mean", mean(ca2)},
           {"other_after_mean", mean(cb2)},
           {"other_before_median", med(ca2)},
           {"other_after_median", med(cb2)},
           {"before_observations", before_obs},
           {"after_observations", after_obs}});
    }
    if (hold_n >= 20 && hold_after / hold_n > hold_before / hold_n * 1.10 + 0.10)
'''
    needle = '    if (hold_n >= 20 && hold_after / hold_n > hold_before / hold_n * 1.10 + 0.10)\n'
    assert s.count(needle) == 1
    s = s.replace(needle, log.lstrip('\n'))
    (D/'fisheye_final_refinement.cpp').write_text(s)

    def remap(x):
        return x.replace(str(ob), '@@BUILD@@').replace(str(B/'InsightAT')+'/', str(repo)+'/').replace('@@BUILD@@', str(ob))
    d = ob/'src/algorithm/CMakeFiles/InsightATAlgorithm.dir'
    flags = []
    for line in (d/'flags.make').read_text().splitlines():
        if line.startswith(('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS')):
            flags += shlex.split(remap(line.split('=', 1)[1]))
    subprocess.run(['nice', '-n', '10', '/usr/bin/c++', '-I'+str(srcdir), *flags, '-fopenmp',
                    '-c', str(D/'fisheye_final_refinement.cpp'),
                    '-o', str(D/'fisheye_final_refinement.cpp.o')], check=True)
    shutil.copy2(BIN/'libInsightATAlgorithm.a', D/'libInsightATAlgorithm.a')
    subprocess.run(['ar', 'r', str(D/'libInsightATAlgorithm.a'),
                    str(D/'fisheye_final_refinement.cpp.o')], check=True)
    subprocess.run(['ranlib', str(D/'libInsightATAlgorithm.a')], check=True)
    cwd = (ob/'src/cli').resolve()
    args = shlex.split((ob/'src/cli/CMakeFiles/isat_incremental_sfm.dir/link.txt').read_text())
    out = []
    i = 0
    while i < len(args):
        a = args[i]
        if a == '-o':
            out += ['-o', str(D/'isat_incremental_sfm')]
            i += 2
            continue
        if not a.startswith('-') and (a.endswith('.o') or a.endswith('.a') or '.so' in a):
            p = (cwd/a).resolve()
            if a.endswith('/isat_incremental_sfm.cpp.o'):
                a = str(BIN/'isat_incremental_sfm.o')
            elif p == ob/'libInsightATAlgorithm.a':
                a = str(D/'libInsightATAlgorithm.a')
            else:
                a = str(p)
        out.append(a)
        i += 1
    subprocess.run(['nice', '-n', '10', *out], cwd=D, check=True)
    if not (D/'data').exists():
        (D/'data').symlink_to(BASE/'data')

def diagnostics():
    result = {}
    for n in MAIN:
        d = W/n
        result[n] = {}
        for mode, extra in [
            ('D', ['--final-reregistration', 'off', '--high-precision-refinement', 'on']),
            ('F', ['--final-refinement-ba-only', 'on'])]:
            name = 'diagnostic-'+mode
            sfm(d, name, 'B-tracks', d/'runs/geo-cpu',
                NEW+['--final-refinement-resume', d/'runs/checkpoint']+extra,
                binary=D, group='supplement')
            out = d/'supplement'/name
            p = out/'sfm/final_refinement/report.json'
            result[n][mode] = dict(
                acceptance=load(p).get('diagnostic_acceptance', []) if p.exists() else [],
                same_as_original=compare_poses(d/f'runs/{mode}/sfm/poses.json', out/'sfm/poses.json'))
        save(D/'results.json', result)
    print(json.dumps(result, indent=1))

def fisheye():
    root = W/'regression'
    fish = B/'direct-match-out-20261225/room1-120'
    geo = fish/'geo'
    cp = root/'fisheye-checkpoint'
    def execute(name, binary, extra):
        out = root/name
        (out/'sfm').mkdir(parents=True, exist_ok=True)
        cmd = [binary/'isat_incremental_sfm', '-t', fish/'room.isat_tracks',
               '-p', fish/'images_all.json', '-m', geo/'pairs.json', '-g', geo,
               '-f', fish/'feat', '-o', out/'sfm', '--fix-intrinsics',
               '--ba-threads', THREADS, '--random-seed', '1',
               '--track-mode', 'prebuilt', '--logical-tracks', '-v'] + extra
        return run(out, 'sfm', cmd)
    execute('fisheye-old-save', BASE,
            ['--final-refinement-save', cp, '--final-refinement-stop-after-save', 'on'])
    execute('fisheye-old-repeat', BASE, [])
    final = ['--final-refinement-resume', cp, '--final-reregistration', 'on',
             '--high-precision-refinement', 'on']
    for label, binary in [('old', BASE), ('new', BIN), ('old-repeat', BASE)]:
        execute(f'fisheye-{label}-replay', binary, final)

    def aligned(a, b):
        a, b = root/a/'sfm/poses.json', root/b/'sfm/poses.json'
        def conv(p):
            return {str(q['image_index']): dict(C=np.array(q['C']), R=np.array(q['R']).reshape(3, 3))
                    for q in load(p)['poses']}
        # align() reports millimeters assuming meters; convert back to reconstruction units.
        x = align(conv(b), conv(a))
        return dict(direct=compare_poses(a, b),
                    aligned_position_rmse=x['position_mm']['rmse']/1000,
                    aligned_position_max=x['position_mm']['max']/1000,
                    rotation_median_deg=x['rotation_deg']['median'])
    result = load(root/'results.json')
    result['fisheye_shared_checkpoint'] = {
        'old_vs_new': aligned('fisheye-old-replay', 'fisheye-new-replay'),
        'old_vs_old_repeat': aligned('fisheye-old-replay', 'fisheye-old-repeat-replay')}
    result['fisheye_incremental_repeat'] = aligned('fisheye-old-incremental', 'fisheye-old-repeat')
    result['fisheye_incremental_aligned'] = aligned('fisheye-old-incremental', 'fisheye-new-incremental')
    result['fisheye_final_aligned'] = aligned('fisheye-old-final', 'fisheye-new-final')
    rounds = {}
    for name in ['fisheye-old-final', 'fisheye-new-final', 'fisheye-old-replay',
                 'fisheye-new-replay', 'fisheye-old-repeat-replay']:
        p = root/name/'sfm/final_refinement/report.json'
        if p.exists():
            r = load(p)
            rounds[name] = dict(rounds=r.get('high_precision_rounds'),
                                final=r.get('final'))
    result['fisheye_rounds'] = rounds
    save(root/'results.json', result)
    print(json.dumps(result, indent=1))

if __name__ == '__main__':
    {'build': build, 'diagnostics': diagnostics, 'fisheye': fisheye}[sys.argv[1]]()
