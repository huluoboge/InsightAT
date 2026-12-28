from evaluate import *

def refinement(p):
    if not p.exists():
        return {}
    r=load(p)
    return dict(
        marked=r.get('detection_initial',{}).get('marked'),
        rounds=[dict(round=x['round'],accepted=x['accepted'],reason=x.get('reason',''))
                for x in r.get('high_precision_rounds',[])],
        reregistered=sum(x.get('accepted',0) for x in r.get('reregistration',[])))

def main():
    s=load(W/'supplement-results.json')
    out={}
    for n,v in s.items():
        o={}
        det=v.get('detection',{})
        ims=det.get('images',[])
        o['detection']=dict(images=len(ims),
            solved=sum(bool(x.get('solved')) for x in ims),
            marked=det.get('marked'),
            keys=sorted(ims[0].keys()) if ims else [])
        for k in ['schedule-4px','G-final']:
            if k in v:
                r=v[k]; a=r.get('accuracy')
                o[k]=dict(registered=r['registered'],exit_code=r.get('exit_code'),
                    time_s=r.get('process_time_s'),memory_mib=r.get('process_peak_rss_mib'),
                    rmse_mm=a['position_mm']['rmse'] if a else None,
                    median_mm=a['position_mm']['median'] if a else None,
                    rotation_median_deg=a['rotation_deg']['median'] if a else None,
                    points=(r.get('structure') or {}).get('points'),
                    intrinsics=r.get('intrinsics'),
                    refinement=refinement(W/n/f'supplement/{k}/sfm/final_refinement/report.json'))
        for k in ['repeat-seed-1','repeat-seed-2']:
            if k in v:
                o[k]={}
                for g,r in v[k].items():
                    a=r.get('accuracy')
                    o[k][g]=dict(registered=r['registered'],time_s=r.get('process_time_s'),
                        memory_mib=r.get('process_peak_rss_mib'),
                        rmse_mm=a['position_mm']['rmse'] if a else None,
                        intrinsics=r.get('intrinsics'),
                        refinement=refinement(W/n/f'{k}/{g}/sfm/final_refinement/report.json'))
        if 'no-distortion' in v:
            r=v['no-distortion']; a=r['accuracy']
            o['no-distortion']=dict(registered=r['registered'],
                rmse_mm=a['position_mm']['rmse'] if a else None,
                median_mm=a['position_mm']['median'] if a else None,
                rotation_median_deg=a['rotation_deg']['median'] if a else None,
                reprojection_median_px=r['structure']['reprojection_px']['median'])
        out[n]=o
    save(W/'supplement-summary.json',out)
    print(json.dumps(out,ensure_ascii=False,indent=1))

if __name__=='__main__':
    main()
