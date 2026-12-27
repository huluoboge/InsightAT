#!/usr/bin/env python3
"""Build a readable index of commands, versions, accuracy, time, and memory.

Usage: python3 make_run_index.py <directory containing all extracted archives>
"""
import csv, json, os, re, shlex, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = Path(sys.argv[1])
GROUPS = {
 'dual-track-out-20261226': '预建轨迹与按需三角化对比',
 'room2-prebuilt-diag-20261227': 'sub BA 采样对照',
 'room2-error-cause-20261227': '大误差原因与几何验证阈值',
 'room2-ba-replay-20261227': '全局 BA 重放与单因素对照',
 'fisheye-final-refinement-20261227': 'room1 和 room2 最终重新注册与高精度优化',
 'fisheye-generalization-20261227': 'room4 和 room6 测试',
}

def read_json(p):
    try:
        return json.loads(p.read_text())
    except (OSError, ValueError):
        return {}

def parse_time(p):
    out = {}
    if not p.exists():
        return out
    for line in p.read_text(errors='replace').splitlines():
        line = line.strip()
        if ':' not in line:
            continue
        k, v = line.split(':', 1)
        v = v.strip()
        if k == 'Command being timed':
            out['command'] = v[1:-1] if v.startswith('"') and v.endswith('"') else v
        elif k.startswith('Elapsed'):
            v = line.rsplit(': ', 1)[-1].strip()
            x = 0.
            for part in v.split(':'):
                x = x * 60 + float(part)
            out['wall_s'] = x
        elif k == 'User time (seconds)':
            out['user_s'] = float(v)
        elif k == 'System time (seconds)':
            out['system_s'] = float(v)
        elif k == 'Maximum resident set size (kbytes)':
            out['peak_rss_gib'] = float(v) / 1024**2
        elif k == 'Exit status':
            out['exit'] = v
        elif k == 'Command terminated by signal':
            out['exit'] = 'signal ' + v
    return out

def shell(c):
    return c if isinstance(c, str) else shlex.join(str(x) for x in c)

def main():
    poses = {r['run']: r for r in csv.DictReader(open(HERE / 'per-frame-summary.csv'))}
    records = []
    for g in GROUPS:
        for d, ds, fs in os.walk(ROOT / g):
            ds.sort()
            p = Path(d)
            rel = str(p.relative_to(ROOT))
            stages = []
            if 'sfm.time' in fs or 'sfm.json' in fs:
                stages.append('sfm')
            elif any(x in fs for x in ['command.json', 'command.txt', 'time.txt']):
                stages.append('')
            for f in fs:
                if f.endswith('.time') and f != 'sfm.time':
                    stages.append(f[:-5])
            for stage in stages:
                tp = p / (f'{stage}.time' if stage else 'time.txt')
                t = parse_time(tp)
                meta = read_json(p / (f'{stage}.json' if stage else 'command.json'))
                command = ''
                env = {}
                if isinstance(meta, dict) and meta.get('command'):
                    command = shell(meta['command'])
                    env = dict(meta.get('env') or {})
                    if meta.get('omp_threads') is not None:
                        env['OMP_NUM_THREADS'] = meta['omp_threads']
                elif not stage and (p / 'command.txt').exists():
                    command = (p / 'command.txt').read_text().strip()
                if not command:
                    command = t.get('command', '')
                if isinstance(meta, dict):
                    for k in ['wall_s', 'user_s', 'system_s', 'peak_rss_gib']:
                        if k in meta and (k not in t or k == 'wall_s'):
                            t[k] = meta[k]
                    if 'exit' not in t and 'exit_code' in meta:
                        t['exit'] = str(meta['exit_code'])
                if not stage and (p / 'exit_code').exists():
                    t['exit'] = (p / 'exit_code').read_text().strip()
                cfg = {} if stage not in ('', 'sfm') else read_json(p / 'sfm/run_config.json')
                code = cfg.get('code') or {}
                version = code.get('commit', '')
                if version and code.get('dirty'):
                    version += ' (dirty)'
                load = ''
                if (p / 'load.txt').exists() and stage in ('', 'sfm'):
                    load = (p / 'load.txt').read_text().strip()
                elif isinstance(meta, dict):
                    load = meta.get('load', '')
                r = dict(group=g, run=rel + (f' [{stage}]' if stage not in ('', 'sfm') else ''),
                         directory=rel, command=command, environment=env,
                         recorded_code=version, load=load,
                         wall_s=t.get('wall_s'), user_s=t.get('user_s'),
                         system_s=t.get('system_s'), peak_rss_gib=t.get('peak_rss_gib'),
                         exit=t.get('exit', ''))
                if stage in ('', 'sfm') and rel in poses:
                    r['pose'] = {k: v for k, v in poses[rel].items() if k != 'run'}
                records.append(r)
    order = list(GROUPS)
    records.sort(key=lambda r: (order.index(r['group']), r['run']))
    (HERE / 'runs.json').write_text(json.dumps(records, ensure_ascii=False, indent=2) + '\n')

    def num(v, digits=2):
        if v is None or v == '':
            return '—'
        return f'{float(v):.{digits}f}'

    lines = [
        '# 全部运行的命令、代码版本、精度、耗时和内存', '',
        '日期：2026-12-27。[返回本日技术报告索引](README.md)。本页由 [data/make_run_index.py](data/make_run_index.py) 从原始归档生成，完整命令和环境变量也保存在 [data/runs.json](data/runs.json)。', '',
        '耗时为进程墙钟时间（room4 和 room6 使用启动脚本记录的时间，其余使用 `/usr/bin/time -v`），内存为 `/usr/bin/time -v` 记录的最大驻留内存。预处理和重建分别列出。最终优化实验大多从保存的增量结果开始，其耗时只包含重放过程。诊断实验有部分并行运行，耗时不能直接用于性能比较。', '',
        '位置误差由保存的位姿重新计算，每个结果独立做 Sim(3) 对齐，口径见 [精度评估口径](evaluation.md)。“代码版本”照录 `run_config.json`；`dirty` 表示构建时记录的工作区有未提交修改，具体说明见 [代码版本](overview.md#代码版本)。“—”表示该次运行没有保存相应记录。', ''
    ]
    for g, title in GROUPS.items():
        rs = [r for r in records if r['group'] == g]
        lines += [f'## {title}', '', f'原始目录：`{g}/`，归档：[data/{g}.tar.xz](data/{g}.tar.xz)。', '',
                  '| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |',
                  '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|']
        for r in rs:
            p = r.get('pose', {})
            v = r['recorded_code']
            v = v[:7] + (' (dirty)' if 'dirty' in v else '') if v else '—'
            count = f"{p['registered']} / {p['evaluated']}" if p else '—'
            name = r['run'][len(g)+1:]
            lines.append(f"| `{name}` | {v} | {count} | {num(p.get('median_mm'))} | {num(p.get('rmse_mm'))} | {num(p.get('p95_mm'))} | {num(p.get('max_mm'))} | {p.get('gt50') or ('0' if p.get('gt50') == '0' else '—')} | {num(r['wall_s'])} | {num(r['user_s'])} | {num(r['peak_rss_gib'])} | {r['exit'] or '—'} |")
        lines += ['', f'### {title}：完整命令', '']
        for r in rs:
            name = r['run'][len(g)+1:]
            lines += [f'**`{name}`**', '']
            if r['command']:
                env = ' '.join(f'{k}={shlex.quote(str(v))}' for k, v in r['environment'].items())
                cmd = (env + ' ' if env else '') + r['command']
                lines += ['```bash', cmd, '```', '']
            else:
                lines += ['未保存命令。', '']
    (HERE.parent / 'runs.md').write_text('\n'.join(lines).rstrip() + '\n')
    print(len(records), 'records')

if __name__ == '__main__':
    main()
