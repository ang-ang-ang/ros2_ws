"""Run on robot: inspect raw RGB-D pairs without creating sessions or commands."""
import argparse
import json
from pathlib import Path
import time

from robot_demo.calibration.rgbd import collect_pair
from robot_demo.calibration.sources import CAMERAS, RosSource


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    report={'hardware_commands_sent':False,'sessions_created':False,'cameras':{}}
    source=RosSource()
    try:
        for camera in CAMERAS:
            errors=[];pairs=[];deadline=time.monotonic()+8
            while time.monotonic()<deadline and len(pairs)<3:
                try:
                    color=source.frame(camera)
                    _,metadata=collect_pair(source,camera,color,None,80)
                    if not pairs or metadata['color']['sequence']!=pairs[-1]['color']['sequence']:pairs.append(metadata)
                except ValueError as exc:errors.append(str(exc))
                time.sleep(.15)
            report['cameras'][camera]={'paired':len(pairs),'pairs':pairs,'recent_errors':errors[-3:]}
        report['all_paired']=all(v['paired']>=3 for v in report['cameras'].values())
    finally:source.close()
    text=json.dumps(report,ensure_ascii=False,indent=2)+'\n'
    if args.out:
        args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(text)
    print(json.dumps({'all_paired':report['all_paired'],'cameras':{k:{'paired':v['paired'],
        'skews_ms':[p['pairing']['skew_ms'] for p in v['pairs']],
        'scale_m_per_unit':v['pairs'][-1]['depth']['scale_m_per_unit'] if v['pairs'] else None,
        'warnings':v['pairs'][-1]['warnings'] if v['pairs'] else v['recent_errors']}
        for k,v in report['cameras'].items()}},ensure_ascii=False))
    if not report['all_paired']:raise SystemExit(1)


if __name__=='__main__':main()
