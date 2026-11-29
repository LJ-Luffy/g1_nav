"""Compact record for one motion, separate from the navigation report."""
import csv
from datetime import datetime
import gzip
from html import escape
import json
from pathlib import Path


def save_report(directory, data, frames):
    folder = Path(directory) / datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f_工位动作')
    folder.mkdir(parents=True)
    with gzip.open(folder / 'trace.csv.gz', 'wt', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(frames[0]))
        writer.writeheader()
        writer.writerows(frames)
    (folder / 'arm_summary.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    metrics = data['metrics']
    rows = [('动作前最大倾角', f"{metrics['standing_tilt_deg']:.1f}°"),
            ('动作中最大倾角', f"{metrics['peak_tilt_deg']:.1f}°"),
            ('机身最大偏移', f"{metrics['peak_drift_cm']:.1f} cm"),
            ('结束时机身偏移', f"{metrics['final_drift_cm']:.1f} cm"),
            ('手臂最大关节跟踪误差', f"{metrics['peak_arm_error_deg']:.1f}°")]
    if 'peak_waist_error_deg' in metrics:
        rows.append(('腰部最大偏离', f"{metrics['peak_waist_error_deg']:.1f}°"))
    if 'grip_error_p95_mm' in metrics:
        rows.append(('试管取放段右手误差 P95', f"{metrics['grip_error_p95_mm']:.1f} mm"))
    for side, label in (('left', '左手'), ('right', '右手')):
        key = side+'_grip_error_p95_mm'
        if key in metrics:
            rows.append((label+'位置跟踪误差 P95', f"{metrics[key]:.1f} mm"))
    if 'peak_foot_shift_cm' in metrics:
        rows.append(('最大足部位移', f"{metrics['peak_foot_shift_cm']:.1f} cm"))
        rows.append(('足底离地次数', str(metrics['foot_lifts'])))
    table = ''.join(f'<tr><th>{label}</th><td>{value}</td></tr>' for label, value in rows)
    title = escape(data['label'])
    result = {'succeeded': '完成', 'stopped': '已停止', 'interrupted': '已中断'}[data['result']]
    mode = 'MuJoCo' if data['mode'] == 'simulation' else 'G1 实机'
    (folder / 'report.html').write_text(f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{title} · 工位动作</title>
<style>body{{font:16px system-ui,sans-serif;color:#172d40;max-width:42rem;margin:3rem auto;padding:0 1rem}}
table{{border-collapse:collapse;width:100%}}th,td{{padding:.75rem;text-align:left;border-bottom:1px solid #cbd8e3}}td{{text-align:right}}
p{{line-height:1.7}}a{{color:#086b91}}</style>
<h1>{title}</h1><p>{mode} · {result} · {metrics['duration_s']:.1f} 秒</p>
<table>{table}</table><p>{escape(data['message'])}</p>
<p>机身偏移以动作开始位置为起点；与导航同时执行时，也包含正常行走距离。</p>
<p>手部位置误差由关节角计算，表示手相对躯干偏离指令位置的距离；P95 表示 95% 的采样不超过此值。</p>
<p><a href="trace.csv.gz">下载采样记录</a></p></html>''')
    return folder
