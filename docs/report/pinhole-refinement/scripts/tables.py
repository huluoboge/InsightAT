#!/usr/bin/env python3
from evaluate import *

def f(x, n=2):
    return '—' if x is None else f'{x:.{n}f}'

def table(headers, rows):
    out = ['| ' + ' | '.join(headers) + ' |',
           '|' + '|'.join(['---'] + ['---:']*(len(headers)-1)) + '|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)

def main():
    R = {n: load(W/n/'evaluation/results.json') for n in MAIN}
    sections = {}

    rows = []
    for n in MAIN:
        d = load(W/n/'dataset.json')
        c = d['cameras'][0]
        rows.append([n, d['total_images'], d['images'], d['ground_truth_images'],
                     f"{c['width']}×{c['height']}", len(d['cameras']),
                     '径向和切向畸变' if n.startswith('euroc') else '无'])
    sections['datasets'] = table(['数据集','原始影像','使用影像','有真值影像','分辨率','相机数','畸变'], rows)

    rows=[]
    for n in MAIN:
        r=R[n]['runs']
        rows.append([n]+[f"{r[g]['registered']} / {f(r[g]['accuracy']['position_mm']['rmse'])}"
                         if r[g].get('accuracy') else '失败' for g in GROUPS])
    sections['overview']=table(['数据集']+GROUPS,rows)

    rows=[]
    for n in MAIN:
        r=R[n]['runs']
        rows.append([n]+[f(r[g]['common_accuracy']['position_mm']['rmse'])
                         if r[g].get('common_accuracy') else '—' for g in GROUPS[:6]]
                    +[len(R[n].get('common_main',[]))])
    sections['common']=table(['数据集']+GROUPS[:6]+['共同影像'],rows)

    rows=[]
    for n in MAIN:
        for g in GROUPS:
            r=R[n]['runs'][g]
            a=r.get('accuracy')
            if not a:
                rows.append([n,g,r['registered']]+['—']*9); continue
            p,q=a['position_mm'],a['rotation_deg']
            rows.append([n,g,f"{r['registered']}/{r['input_images']}",a['count'],
                         f(p['median']),f(p['rmse']),f(p['p95']),f(p['max']),
                         a['position_gt_50mm'],f(q['median'],3),f(q['p95'],3)])
    sections['accuracy']=table(['数据集','组别','注册','评估影像','位置中位数 mm','位置 RMSE mm',
                                '位置 P95 mm','位置最大 mm','>50 mm','旋转中位数 °','旋转 P95 °'],rows)

    rows=[]
    for n in MAIN:
        for g in GROUPS:
            r=R[n]['runs'][g]; t=r['resources']
            rows.append([n,g,f(t['geometry_s']),f(t['tracks_s']),f(t['sfm_s']),
                         f(t['final_stage_s']) if g in 'CDEF' else '—',
                         f(t['reconstruction_s']),f(t['total_s']),
                         f(t['sfm_peak_rss_mib'],1),f(t['total_peak_rss_mib'],1)])
    sections['resources']=table(['数据集','组别','几何验证 s','建轨 s','重建 s','其中最终阶段 s',
                                 '几何至重建合计 s','含共享前端 s','重建峰值 MiB','全流程峰值 MiB'],rows)

    rows=[]
    for n in MAIN:
        p=R[n]['preprocessing']
        d=W/n
        rows.append([n,f(p['create_s']),f(p['extract_s']),f(p['shared_s']-p['create_s']-p['extract_s']),
                     f(p['cuda_geo_s']),f(p['cpu_geo_s']),
                     len(load(d/'input/geo/pairs.json')['pairs']),
                     len(load(d/'runs/geo-cpu/pairs.json')['pairs'])])
    sections['preprocessing']=table(['数据集','创建项目 s','特征提取 s','描述子匹配 s','CUDA 几何 s',
                                     'CPU 几何 s','CUDA 验证像对','CPU 验证像对'],rows)

    rows=[]
    for n in MAIN:
        for g in GROUPS:
            r=R[n]['runs'][g]; s=r.get('structure')
            if not s: continue
            rows.append([n,g,s['points'],s['observations'],f(s['reprojection_px']['median'],3),
                         f(s['reprojection_px']['rmse'],3),s['behind_camera'],
                         r['logical_tracks']['split'] if g in ['B','G'] else '—',
                         r['logical_tracks']['merged'] if g in ['B','G'] else '—',
                         '是' if r['intrinsics']['unchanged'] else '否'])
    sections['structure']=table(['数据集','组别','三维点','观测','重投影中位数 px','重投影 RMSE px',
                                 '相机后方观测','轨迹拆分','轨迹合并','内参不变'],rows)

    rows=[]
    for n in MAIN:
        for g in 'CDEF':
            p=W/n/f'runs/{g}/sfm/final_refinement/report.json'
            if not p.exists(): continue
            r=load(p)
            rr=r.get('reregistration',[])
            rounds=r.get('high_precision_rounds',[])
            reasons=[]
            for x in rounds:
                if not x['accepted']:
                    reasons.append(f"第 {x['round']} 轮：{x['reason']}")
            if 'control_ba' in r and not r['control_ba']['accepted']:
                reasons.append(r['control_ba']['reason'])
            for x in rr:
                if x.get('global_ba_accepted') is False:
                    reasons.append('重新注册后 BA：'+x.get('global_ba_reason',''))
            ra=r.get('reregistration_acceptance')
            if ra and not ra['accepted']:
                reasons.append('重新注册：'+ra['reason'])
            rows.append([n,g,r.get('detection_initial',{}).get('marked','—'),
                         sum(x.get('accepted',0) for x in rr),
                         sum(x.get('failed',0) for x in rr),
                         f"{sum(bool(x['accepted']) for x in rounds)}/{len(rounds)}" if rounds else '—',
                         r.get('newly_registered','—'),
                         '；'.join(reasons) if reasons else '无'])
    sections['refinement']=table(['数据集','组别','初始标记','重新注册成功次数','重新注册失败次数',
                                  '高精度接受轮数','新增注册','回滚原因'],rows)

    rows=[]
    for n in MAIN:
        r=R[n]
        a=r.get('checkpoint_accuracy')
        rows.append([n,r.get('checkpoint_registered','—'),
                     f(a['position_mm']['rmse']) if a else '—',
                     f(r['checkpoint_run']['wall_s']),f(r['runs']['B']['process_time_s'])])
    sections['checkpoints']=table(['数据集','检查点注册数','检查点位置 RMSE mm','保存检查点运行 s','B 运行 s'],rows)

    (W/'tables.json').write_text(json.dumps(sections,ensure_ascii=False,indent=2)+'\n')
    (W/'tables.md').write_text('\n\n'.join(f'## {k}\n\n{v}' for k,v in sections.items())+'\n')

if __name__=='__main__':
    main()
