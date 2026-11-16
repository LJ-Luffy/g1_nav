"""Navigation evaluation: report. Read-only with respect to navigation."""
from g1_nav.paths import REPORT_TEMPLATES
import base64
from datetime import datetime
import html
import io
import json
import math
from pathlib import Path
import statistics
import tempfile
from g1_nav.evaluation.schema import (RESULT_NAMES, MODE_NAMES)
from g1_nav.evaluation.metrics import (goal_end_reason, report_setup, add_failure_evidence, number, validate_arrival_result, control_diagnostics_summary, navigation_fault, digest, load_csv, context_from_report, report_speed_trend, report_arrival_values)

def basic_report(directory, context, message='记录进行中；结束导航后自动生成图表。'):
    payload = json.dumps(context, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    (Path(directory) / 'report.html').write_text(
        '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>导航评价</title>'
        '<body><h1>导航评价</h1><p>'+html.escape(message)+'</p>'
        '<script id="evaluation-context" type="application/json">'+payload+'</script></body></html>',
        encoding='utf-8')


def build_report(directory, context=None):
    """Runs after recording; all plots are embedded, with no network assets."""
    directory = Path(directory).resolve()
    context = context or context_from_report(directory / 'report.html')
    goals = load_csv(directory / 'goals.csv')
    # Apply the same audit when regenerating an old report. Original CSV status
    # codes remain evidence; this never rewrites historical measurements.
    for goal in goals:
        validate_arrival_result(goal, context.get('hardware', {}))
    add_failure_evidence(goals, directory, context)
    trace = load_csv(directory / 'trace.csv', limit=6000)
    eligible = [g for g in goals if g.get('partial') != '1'
                and g.get('result') in ('succeeded', 'failed', 'inconsistent_success')]
    success = [g for g in eligible if g['result'] == 'succeeded']
    errors = [number(g.get('position_error_m')) for g in success]
    errors = [value*100 for value in errors if value is not None]
    manual_errors = [number(g.get('manual_position_error_cm')) for g in success]
    manual_errors = [value for value in manual_errors if value is not None and value >= 0]
    fmt = lambda value, digits=2: '—' if number(value) is None else f'{float(value):.{digits}f}'
    figures, warnings = [], list(context.get('warnings', []))
    speed_figure=truth_figure=raw_speed_figure=turn_figure=None
    is_simulation=context.get('mode') in ('gazebo','mujoco')
    truth_goals=[g for g in success if number(g.get('truth_position_error_m')) is not None] if is_simulation else []
    if context.get('source_age_basis') != 'bridge_snapshot':
        warnings.append('旧版 CSV 的输入年龄含状态上报等待时间；本报告时间线已改用速度出口实际保护状态，原始 CSV 保留。')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import numpy as np
        from matplotlib import font_manager
        font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
        if font.exists():
            font_manager.fontManager.addfont(str(font))
            plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
        plt.rcParams.update({'axes.unicode_minus': False, 'font.size': 11,
            'axes.spines.top':False,'axes.spines.right':False,
            'axes.labelcolor':'#526779','xtick.color':'#526779','ytick.color':'#526779',
            'axes.edgecolor':'#c2cdd5','grid.color':'#dfe6ec'})

        def save(fig, title):
            buffer = io.BytesIO()
            fig.savefig(buffer, format='png', dpi=120, bbox_inches='tight')
            plt.close(fig)
            figures.append((title, base64.b64encode(buffer.getvalue()).decode()))

        def series(key):
            return np.array([number(row.get(key)) if number(row.get(key)) is not None else np.nan for row in trace])

        if trace:
            t = series('t_s')
            fig, ax = plt.subplots(figsize=(10, 6))
            map_info = context.get('map', {})
            map_path = Path(map_info.get('image', ''))
            if map_info.get('snapshot_png') or (map_path.is_file() and digest(map_path) == map_info.get('sha256')):
                from PIL import Image
                from matplotlib.transforms import Affine2D
                if map_info.get('snapshot_png'):
                    image = Image.open(io.BytesIO(base64.b64decode(map_info['snapshot_png'])))
                    width, height = map_info['source_size']
                else:
                    image = Image.open(map_path)
                    width, height = image.size
                    image.thumbnail((1200, 1200))
                    snapshot = io.BytesIO()
                    image.save(snapshot, format='PNG')
                    map_info.update(snapshot_png=base64.b64encode(snapshot.getvalue()).decode(), source_size=[width, height])
                resolution = map_info['resolution']
                ox, oy, yaw = map_info['origin']
                transform = Affine2D().rotate(yaw).translate(ox, oy)+ax.transData
                ax.imshow(image, cmap='gray', origin='upper', extent=(0, width*resolution, 0, height*resolution),
                          transform=transform, alpha=0.65)
                corners = np.array([[0, 0], [width*resolution, 0], [0, height*resolution], [width*resolution, height*resolution]])
                rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
                ax.update_datalim(corners @ rotation.T+[ox, oy])
            elif map_info:
                warnings.append('地图文件缺失或已更换，轨迹图未叠加地图。')
            valid = series('pose_valid') == 1
            x, y = series('x_m'), series('y_m')
            x[~valid], y[~valid] = np.nan, np.nan
            # Keep each Action separate, including across missing samples.
            # Several out-and-back goals otherwise look like one branching path.
            goal_ids = np.array([row.get('goal_id', '') for row in trace])
            known_ids = [goal.get('goal_id', '') for goal in goals if goal.get('goal_id')]
            idle = ~np.isin(goal_ids, known_ids)
            ax.plot(np.where(idle, x, np.nan), np.where(idle, y, np.nan),
                    color='#a5adb4', linewidth=1, label='任务间位置' if idle.any() else None)
            color = '#146b84'
            for index, goal in enumerate(goals):
                selected = goal_ids == goal.get('goal_id')
                ax.plot(np.where(selected, x, np.nan), np.where(selected, y, np.nan),
                        color=color, linewidth=2, label='定位估计轨迹' if index == 0 else None)
            if is_simulation and any(number(r.get('truth_x_m')) is not None for r in trace):
                ax.plot(series('truth_x_m'),series('truth_y_m'),color='#36a06b',linewidth=1.5,label='仿真真值轨迹')
            shown_results = set()
            for index, goal in enumerate(goals):
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    result = goal.get('result')
                    if result == 'succeeded' and str(goal.get('truth_arrival_ok'))=='0':
                        color, marker, label = '#ae651d', 'D', '系统成功、真值超差'
                    elif result == 'succeeded':
                        color, marker, label = '#258461', '*', '成功目标'
                    elif result in ('failed', 'inconsistent_success'):
                        color, marker, label = '#bf5144', 'X', '未到达目标'
                    else:
                        color, marker, label = '#b78027', 'D', '取消/中断等其他目标'
                    ax.scatter([gx], [gy], marker=marker, s=95, color=color,
                               label=label if label not in shown_results else None, zorder=5)
                    shown_results.add(label)
                    ax.annotate(str(index+1), (gx, gy), xytext=(5, 5), textcoords='offset points')
                else:
                    # A terminal measurement is not the requested target and
                    # cannot supply arrival error. Still identify this route.
                    ex, ey = number(goal.get('end_x_m')), number(goal.get('end_y_m'))
                    if ex is not None and ey is not None:
                        label = '结束位置（目标坐标缺失）'
                        ax.scatter([ex], [ey], marker='o', s=65, facecolors='none',
                                   edgecolors=color, zorder=5,
                                   label=label if label not in shown_results else None)
                        shown_results.add(label)
                        ax.annotate(str(index+1), (ex, ey), xytext=(5, 5), textcoords='offset points')
            ax.set(xlabel='地图 x / m', ylabel='地图 y / m', title='机器人走过的路线与目标位置')
            plot_x = list(x[np.isfinite(x)])
            plot_y = list(y[np.isfinite(y)])
            for goal in goals:
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    plot_x.append(gx)
                    plot_y.append(gy)
            if plot_x and plot_y:
                padding = max(0.5, 0.12*max(max(plot_x)-min(plot_x), max(plot_y)-min(plot_y)))
                ax.set_xlim(min(plot_x)-padding, max(plot_x)+padding)
                ax.set_ylim(min(plot_y)-padding, max(plot_y)+padding)
            ax.set_aspect('equal', adjustable='box')
            ax.legend(loc='upper left', bbox_to_anchor=(1.02, 1), borderaxespad=0, fontsize=9)
            ax.grid(alpha=0.15)
            save(fig, '蓝线为各目标的定位估计轨迹，往返路线会重叠；灰线为任务间位置，编号对应目标结果表。空心圆仅表示任务结束位置（目标坐标缺失），不作为到达精度依据；路径空白表示任务切换或定位数据缺失。仿真真值轨迹另见图例。')

            # User-facing speed: one readable trend. Instantaneous gait motion
            # belongs in diagnostics, not on top of the navigation estimate.
            duration=max(0.,float(np.nanmax(t)-np.nanmin(t))) if np.isfinite(t).any() else 0.
            window=max(1.,math.ceil(duration/1200))
            trend=report_speed_trend(trace,window)
            if trend['t']:
                fig,ax=plt.subplots(figsize=(10,2.8))
                if len(goals)<=10:
                    for i,g in enumerate(goals,1):
                        start,end=number(g.get('start_s')),number(g.get('end_s'))
                        if start is not None and end is not None and end>start:
                            if i%2: ax.axvspan(start,end,color='#edf3f8',alpha=.6,zorder=0)
                            ax.text((start+end)/2,1.02,f'目标 {i}',transform=ax.get_xaxis_transform(),
                                    ha='center',va='bottom',fontsize=9,color='#617586')
                ax.plot(trend['t'],trend['speed'],color='#2478a9',linewidth=2)
                ax.set(xlabel='本轮记录时间 / s',ylabel='行走速度 / m/s',ylim=(0,None))
                ax.grid(axis='y',alpha=.65)
                save(fig,f'蓝线表示里程计估计的行走速度，每 {window:g} 秒取平均。0 表示平移很小；空白表示没有有效数据或任务切换。上方目标编号（如有）用于区分不同任务。')
                speed_figure=figures.pop()
                fig,ax=plt.subplots(figsize=(10,2.5))
                ax.plot(trend['t'],trend['turn'],color='#976b33',linewidth=1.6)
                ax.axhline(0,color='#b6c2cb',linewidth=.8)
                ax.set(xlabel='本轮记录时间 / s',ylabel='转向速度 / °/s')
                ax.grid(axis='y',alpha=.65)
                save(fig,f'里程计估计，每 {window:g} 秒取时间加权平均。正数为向左转，负数为向右转；接近 0 表示基本不转向。')
                turn_figure=figures.pop()

            fig,axes=plt.subplots(3 if is_simulation and any(number(r.get('truth_speed_mps')) is not None for r in trace) else 2,
                                  1,figsize=(10,6),sharex=True)
            axes[0].plot(t,np.hypot(series('output_vx_mps'),series('output_vy_mps')),color='#6c7886',linewidth=1.1)
            axes[0].set_ylabel('指令 / m/s');axes[0].set_title('安全检查后指令：系统希望机器人走多快',loc='left',fontsize=11)
            axes[1].plot(t,np.hypot(series('vx_mps'),series('vy_mps')),color='#2478a9',linewidth=1.1)
            axes[1].set_ylabel('估计 / m/s');axes[1].set_title('里程计估计：导航使用的速度反馈',loc='left',fontsize=11)
            if is_simulation and any(number(r.get('truth_speed_mps')) is not None for r in trace):
                axes[2].plot(t,series('truth_speed_mps'),color='#39877b',linewidth=.8,alpha=.7)
                axes[2].set_ylabel('真值 / m/s');axes[2].set_title('仿真真值：机身参考点速度，可能包含步态摆动',loc='left',fontsize=11)
            axes[-1].set_xlabel('本轮记录时间 / s')
            finite_speed=np.concatenate([line.get_ydata() for ax in axes for line in ax.lines])
            finite_speed=finite_speed[np.isfinite(finite_speed)]
            upper=max(.1,float(max(finite_speed))*1.05) if len(finite_speed) else .1
            for ax in axes: ax.grid(axis='y',alpha=.5);ax.set_ylim(0,upper)
            fig.tight_layout(h_pad=1.2)
            save(fig,'各速度来源分开显示，纵轴尺度相同；保留原始采样，不作速度平滑。仿真真值尖峰可能来自步态摆动，不能仅凭尖峰认定导航指令抽搐。')
            raw_speed_figure=figures.pop()
            if is_simulation and any(number(r.get('localization_error_m')) is not None for r in trace):
                fig,axes=plt.subplots(2,1,figsize=(10,4),sharex=True)
                axes[0].plot(t,100*series('localization_error_m'),color='#146b84')
                axes[1].plot(t,series('localization_yaw_error_deg'),color='#d97918')
                axes[0].set_ylabel('定位位置偏差 / cm');axes[1].set_ylabel('定位朝向偏差 / °')
                axes[1].set_xlabel('本轮时间 / s')
                for ax in axes: ax.grid(alpha=.2)
                save(fig,'同一时间、同一地图坐标系下，定位估计与仿真真值的差。未用轨迹拟合消除漂移；缺失或无法对齐时留空。')
                truth_figure=figures.pop()

            fig, axes = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
            for ax,component,label,scale in zip(axes,['vx_mps','vy_mps','wz_rps'],
                    ['前后 / m/s','左右 / m/s','转向 / °/s'],[1,1,180/math.pi]):
                ax.plot(t,scale*series('output_'+component),'--',color='#7c8792',label='安全检查后指令',linewidth=1)
                ax.plot(t,scale*series(component),color='#2478a9',label='里程计估计',linewidth=1)
                ax.set_ylabel(label);ax.axhline(0,color='#c3cdd5',linewidth=.7);ax.grid(axis='y',alpha=.5)
            axes[0].legend(loc='upper left',bbox_to_anchor=(0,1.45),ncol=2,frameon=False)
            axes[-1].set_xlabel('本轮记录时间 / s')
            fig.tight_layout()
            save(fig, '前后、左右和转向分开显示，避免混用纵轴。指令被接受不代表机器人已执行；里程计反馈仍是估计。')

            camera_available=any(number(r.get('camera_receive_fps')) is not None or r.get('camera_state') in ('fresh','stale') for r in trace)
            fig, axes = plt.subplots(2 if camera_available else 1, 1, figsize=(10,5 if camera_available else 2.8),sharex=True,squeeze=False)
            axes=axes[:,0]
            events = [('相机停帧', lambda r: r.get('camera_state') == 'stale'),
                      ('障碍保护', lambda r: 'collision_' in r.get('blocked', '')),
                      ('状态观测中断', lambda r: r.get('state') == 'status_missing'),
                      ('点云无效/过时', lambda r: navigation_fault(r, 'cloud') or navigation_fault(r, 'marking')),
                      ('里程计无效/过时', lambda r: navigation_fault(r, 'odom')),
                      ('控制等待/超时', lambda r: navigation_fault(r, 'controller') or navigation_fault(r, 'cmd')),
                      ('定位异常', lambda r: navigation_fault(r, 'localization_health') or
                       navigation_fault(r, 'localization'))]
            if not camera_available: events=events[1:]
            cadence=statistics.median([b-a for a,b in zip(t,t[1:]) if b>a]) if len(t)>1 else .2
            for index, (name, predicate) in enumerate(events):
                active = np.array([predicate(row) and (name=='相机停帧' or bool(row.get('goal_id'))) for row in trace])
                spans=[]
                for i in np.flatnonzero(active):
                    if not math.isfinite(t[i]): continue
                    right=t[i]+min(cadence,t[i+1]-t[i] if i+1<len(t) else cadence)
                    if spans and t[i]<=sum(spans[-1])+1e-6: spans[-1]=(spans[-1][0],right-spans[-1][0])
                    else: spans.append((t[i],max(.001,right-t[i])))
                axes[0].broken_barh(spans,(index-.24,.48),facecolors='#ae7133' if name=='障碍保护' else '#577d9c')
            axes[0].set_yticks(range(len(events)), [item[0] for item in events])
            axes[0].set_title('诊断标记出现的时段',loc='left',fontsize=11)
            axes[0].grid(axis='x',alpha=.3)
            if camera_available:
                axes[1].plot(t, series('camera_receive_fps'),label='相机接纳',color='#2478a9')
                axes[1].plot(t, series('camera_display_fps'),label='本机发布',color='#ae7133',linestyle='--')
                axes[1].set_ylabel('相机 / FPS');axes[1].legend(frameon=False,ncol=2)
            axes[-1].set_xlabel('本轮记录时间 / s')
            fig.tight_layout()
            save(fig, '色条表示相应诊断标记出现，不等于一次任务失败，也不直接证明停顿原因。导航只标记活动目标时段；相机帧率不是 RViz 帧率。')

            fig, ax = plt.subplots(figsize=(10, 3))
            recorder_label = ('记录进程 CPU（整机口径）' if context.get('recorder_cpu_basis') == 'system'
                              else '记录进程 CPU（单核=100%）')
            for key, label in [('cpu_pct', '整机 CPU'), ('memory_pct', '整机内存'), ('recorder_cpu_pct', recorder_label)]:
                ax.plot(t, series(key), label=label)
            ax.set(xlabel='本轮时间 / s', ylabel='使用率 / %', title='资源开销')
            ax.legend(loc='best')
            ax.grid(alpha=0.2)
            save(fig, '资源曲线，用于与关闭记录时的同路线测试对照。')
    except (ImportError, OSError, ValueError, KeyError) as error:
        warnings.append('图表生成受限，CSV 与结果表仍保留：'+str(error))

    def esc(value):
        return html.escape(str(value))

    setup = report_setup(context)
    # Persist a verified old snapshot too: later cache cleanup must not change
    # this report's settings. Unknown historical values stay unknown.
    context['navigation_setup'] = setup
    planner_names = {'smac_2d': 'Smac 2D', 'navfn': 'NavFn', 'mppi': 'MPPI', 'rpp': 'RPP',
        'nav2_smac_planner/SmacPlanner2D': 'Smac 2D', 'nav2_smac_planner::SmacPlanner2D': 'Smac 2D',
        'nav2_navfn_planner/NavfnPlanner': 'NavFn', 'nav2_navfn_planner::NavfnPlanner': 'NavFn',
        'nav2_mppi_controller::MPPIController': 'MPPI',
        'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController': 'RPP'}
    global_name = planner_names.get(setup.get('global_planner'), setup.get('global_planner') or '未记录')
    if setup.get('rectangular_route_check'):
        global_name += ' · 含矩形路线复核'
    local_name = planner_names.get(setup.get('local_planner'), setup.get('local_planner') or '未记录')
    if setup.get('motion_model') == 'Omni':
        local_name += ' · 全向'
    frequencies = setup.get('frequencies', {})
    def hz(key):
        value = number(frequencies.get(key))
        return f'{value:g} Hz' if value is not None else '未记录'
    single, multiple = hz('replan_single'), hz('replan_multiple')
    replan = single if single == multiple else f'单点 {single} / 多点 {multiple}'
    frequency_rows = [('路线重规划', replan), ('局部控制', hz('controller')),
        ('速度平滑', hz('smoother')),
        ('局部地图', '更新 '+hz('local_update_frequency')+' / 发布 '+hz('local_publish_frequency')),
        ('全局地图', '更新 '+hz('global_update_frequency')+' / 发布 '+hz('global_publish_frequency'))]
    setup_html = '<section><h2>本次导航设置</h2><div class="planners"><div><span>全局规划器 · 找路</span><strong>'+esc(global_name)+'</strong></div><div><span>局部规划器 · 跟踪与避障</span><strong>'+esc(local_name)+'</strong></div></div>'
    setup_html += '<div class="frequency-grid">'+''.join('<div><span>'+esc(k)+'</span><strong>'+esc(v)+'</strong></div>' for k,v in frequency_rows)+'</div>'
    setup_html += '<p class="muted">以上为本轮保存的配置值，不是实测运行频率；地图更新是计算，地图发布是向 RViz 等发送结果。'
    if setup.get('source') == 'hardware_only':
        setup_html += '旧记录未保存完整运行配置，缺失项标为“未记录”。'
    elif setup.get('source') == 'verified_historical_yaml':
        setup_html += '旧记录已用配置文件校验值核对，无法核对的项仍留空。'
    setup_html += '</p></section>'

    rows, details, concerns = [], [], []
    reason_labels = dict(recovery_status='明确终止状态', log_clue='日志线索，具体原因未确认',
                         unknown='原因未确认', arrival_check='到达核验', simulation_contact='仿真接触检测')
    for index, goal in enumerate(goals, 1):
        result = goal.get('result', '')
        reason, source = goal_end_reason(goal, context.get('hardware', {}))
        label = RESULT_NAMES.get(result, result or '未记录')
        if result == 'inconsistent_success': label = '未到达（系统报成功）'
        truth_bad = is_simulation and result == 'succeeded' and str(goal.get('truth_arrival_ok')) == '0'
        needs_attention = result in ('failed','inconsistent_success') or truth_bad
        category = 'other' if goal.get('partial')=='1' else ('attention' if needs_attention else ('success' if result == 'succeeded' else 'other'))
        badge = 'good' if result == 'succeeded' else ('bad' if needs_attention else 'neutral')
        gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
        target = f'({gx:.2f}, {gy:.2f}) m' if gx is not None and gy is not None else ('多点任务' if goal.get('action') == 'navigate_through_poses' else '目标坐标未记录')
        if goal.get('target_name'):
            target=str(goal['target_name'])+' · 第'+str(goal.get('target_cycle') or 1)+'轮 · '+target
        status = '<span class="badge '+badge+'">'+esc(label)+'</span>'
        if truth_bad:
            status += '<small class="attention-text">真值超出容差</small>'
            reason = '系统按定位估计报告成功，但仿真真值位置或朝向超出容差。'
        pos,yaw,basis = report_arrival_values(goal,is_simulation)
        if result in ('succeeded','inconsistent_success'):
            error_html = '<strong>'+fmt(100*pos if pos is not None else None,1)+' cm</strong><small>朝向 '+fmt(yaw,1)+'° · '+basis+'</small>'
        else:
            error_html = '未到达' if result == 'failed' else '—'
        reason_html = esc(reason or '系统报告到达')
        if reason and source in reason_labels: reason_html += '<small>'+esc(reason_labels[source])+'</small>'
        if goal.get('partial') == '1': status += '<small>中途加入记录</small>'
        cells = ['<a href="#goal-detail-'+str(index)+'"><strong>目标 '+str(index)+'</strong></a><small>'+esc(target)+'</small>',status,
                 fmt(goal.get('duration_s'),1)+' s'+('<small>仿真 '+fmt(goal['sim_duration_s'],1)+' s</small>' if number(goal.get('sim_duration_s')) is not None else ''),
                 fmt(goal.get('distance_m'),2)+' m', error_html,
                 '<strong>'+fmt(goal.get('mean_speed_mps'))+' m/s</strong><small>最高采样 '+fmt(goal.get('max_speed_mps'))+' m/s</small>',
                 fmt(goal.get('pause_count'),0)+' 次<small>'+fmt(goal.get('pause_time_s'),1)+' s</small>',reason_html]
        rows.append('<tr data-result="'+category+'"'+(' class="attention-row"' if needs_attention else '')+'>'+''.join(
            '<td'+(' class="reason"' if k==len(cells)-1 else '')+'>'+v+'</td>' for k,v in enumerate(cells))+'</tr>')
        if needs_attention: concerns.append('<li><a href="#goal-detail-'+str(index)+'">目标 '+str(index)+'</a>：'+esc(reason or '原因尚未确认')+'</li>')
        extra = dict(结束说明=reason or '到达目标', 行走距离米=goal.get('distance_m'),
                     平均速度米每秒=goal.get('mean_speed_mps'),最高采样速度米每秒=goal.get('max_speed_mps'),
                     最长停顿秒=goal.get('longest_pause_s'),起步等待秒=goal.get('first_motion_s'),
                     横移里程占比百分比=goal.get('lateral_pct'),后退里程占比百分比=goal.get('reverse_pct'),
                     规划请求次数=goal.get('planning_attempts'),路径更新次数=goal.get('replans'),
                     恢复次数=goal.get('recoveries'),保护停车次数=goal.get('guard_stop_count'),
                     位置估计误差厘米=(100*number(goal.get('position_error_m')) if number(goal.get('position_error_m')) is not None else None),
                     朝向估计误差度=goal.get('yaw_error_deg'),
                     人工实测位置误差厘米=goal.get('manual_position_error_cm'),人工实测朝向误差度=goal.get('manual_yaw_error_deg'),
                     人工碰撞次数=goal.get('manual_collision_count'),人工接管次数=goal.get('manual_takeover_count'),人工备注=goal.get('manual_note'))
        details.append('<details class="goal-detail" id="goal-detail-'+str(index)+'"><summary>目标 '+str(index)+' · '+esc(label)+' · 详细记录</summary><dl>'+''.join(
            '<dt>'+esc(k)+'</dt><dd>'+esc(v if v not in ('',None) else '—')+'</dd>' for k,v in extra.items())+'</dl></details>')
    failed = len(eligible)-len(success)
    other = len(goals)-len(eligible)
    rate = f'{100*len(success)/len(eligible):.1f}%' if eligible else '—'
    means=[number(g.get('mean_speed_mps')) for g in goals if number(g.get('mean_speed_mps')) is not None]
    peaks=[number(g.get('max_speed_mps')) for g in goals if number(g.get('max_speed_mps')) is not None]
    pauses=[number(g.get('pause_count')) for g in goals if number(g.get('pause_count')) is not None]
    pause_times=[number(g.get('pause_time_s')) for g in goals if number(g.get('pause_time_s')) is not None]
    main_errors=[100*float(g['truth_position_error_m']) for g in truth_goals] if truth_goals else errors
    error_basis='仿真真值' if truth_goals else '定位估计'
    truth_checked=[g for g in success if str(g.get('truth_arrival_ok')) in ('0','1')] if is_simulation else []
    truth_passed=sum(str(g.get('truth_arrival_ok'))=='1' for g in truth_checked)
    cards=[('系统成功率',rate,f'成功 {len(success)} / 已完成 {len(eligible)} 个'),
           ('到达位置误差',fmt(statistics.mean(main_errors) if main_errors else None,1)+' cm',error_basis+f' · 成功目标中 {len(main_errors)} 个有效样本'),
           ('各目标平均速度',fmt(statistics.mean(means) if means else None)+' m/s','任务均值的平均，包含停车等待'),
           ('途中停顿',fmt(sum(pauses) if pauses else None,0)+' 次','累计 '+fmt(sum(pause_times) if pause_times else None,1)+' s，排除终点附近调整')]
    mode = MODE_NAMES.get(context.get('mode'), context.get('mode','未知模式'))
    payload = json.dumps(context,ensure_ascii=False,allow_nan=False).replace('<','\\u003c')
    page = (REPORT_TEMPLATES/'report_head.html').read_text(encoding='utf-8')
    started_label=context.get('started_at','')
    try: started_label=datetime.fromisoformat(started_label).strftime('%Y-%m-%d %H:%M:%S')
    except (ValueError,TypeError): pass
    page += '<header><div class="eyebrow">G1 · 导航测试</div><h1>导航测试报告</h1><p class="muted">'+esc(started_label)+' · '+esc(mode)+' · 地图 '+esc(context.get('map_name',''))+'</p>'
    page += '<p class="muted">先看目标是否完成，再看误差与行走是否连续。点击目标编号可查看详细记录。</p></header>'
    page += '<nav aria-label="报告导航"><a href="#overview">测试概况</a><a href="#goal-results">目标结果</a><a href="#trajectory">行走轨迹</a><a href="#motion-speed">速度趋势</a><a href="#diagnostics">详细诊断</a></nav>'
    page += '<section id="overview"><h2>测试概况</h2><p class="lead">'+(f'{len(eligible)} 个已完成目标：{len(success)} 个成功，{failed} 个未到达。' if eligible else '本轮尚无可计入成功率的已完成目标。')+'</p>'
    if context.get('simulation_test'):
        test=context['simulation_test']
        page += '<p class="muted">固定目标测试：'+esc(test.get('label',''))+' · '+esc(
            '目标序列执行完成' if test.get('action_sequence_completed') else '未执行完：'+str(test.get('error') or '测试中断'))+'。精度仍按下方误差与真值核验判断。</p>'
    if context.get('simulation_failure'):
        failure=context['simulation_failure']
        reason={'pedestrian_contact':'与行人发生接触','obstacle_contact':'与桌椅或设备发生接触',
                'fallen_or_invalid_state':'跌倒或物理状态异常'}.get(failure.get('reason'),'物理引擎报告试验失败')
        page += '<p class="notice"><strong>仿真已终止：</strong>'+esc(reason)+'。即使当时没有活动目标，也不作为一次正常完成的测试。</p>'
    if other: page += '<p class="muted">另有 '+str(other)+' 个取消、换目标、中断或中途加入的记录，单独保留，不计入上述成功率。</p>'
    if not context.get('finished_at'): page += '<p class="notice">记录尚未结束，当前仅为已保存数据的快照。</p>'
    if context.get('recording_error') or context.get('dropped_samples') or context.get('trace_limit_reached'):
        page += '<p class="notice">本轮记录不完整，汇总仅基于已保存数据。缺失数据不能解释为零误差或无异常。</p>'
    page += '<div class="cards">'+''.join('<div class="card"><span>'+esc(title)+'</span><strong>'+esc(value)+'</strong><small>'+esc(note)+'</small></div>' for title,value,note in cards)+'</div>'
    if is_simulation:
        if truth_checked:
            page += '<p class="'+('notice' if truth_passed<len(truth_checked) else 'success-note')+'"><strong>仿真真值核验：'+f'{truth_passed} / {len(truth_checked)} 个达标。</strong> 同时检查位置和朝向，独立于系统成功状态。'
            if len(truth_checked)<len(success): page += f'另有 {len(success)-len(truth_checked)} 个系统成功目标缺少完整真值核验。'
            page += '</p>'
    else:
        page += '<p class="guide">实机误差来自定位估计；实际作业精度仍需卷尺、标记点等独立测量。</p>'
        if context.get('mode')=='dry_run': page += '<p class="notice">本轮为拟发送速度测试，没有输出实机运动指令，不能作为实体机器人导航成绩。</p>'
    if concerns:
        page += '<div class="notice"><strong>需要关注的目标</strong><ul>'+''.join(concerns[:5])+'</ul>'
        if len(concerns)>5: page += '<p>另有 '+str(len(concerns)-5)+' 个需关注目标，可在下方结果表中筛选查看。</p>'
        page += '</div>'
    nav_config=context.get('hardware',{}).get('navigation',{})
    xy_limit,yaw_limit=number(nav_config.get('xy_goal_tolerance')),number(nav_config.get('yaw_goal_tolerance'))
    tolerance='位置 ≤ '+fmt(100*xy_limit if xy_limit is not None else None,1)+' cm · 朝向 ≤ '+fmt(math.degrees(yaw_limit) if yaw_limit is not None else None,1)+'°'
    page += '<div class="reading-key"><span><strong>全局：</strong>'+esc(global_name)+'</span><span><strong>局部：</strong>'+esc(local_name)+'</span><span>控制 '+esc(hz('controller'))+' · 重规划 '+esc(replan)+'</span><a href="#configuration">完整配置</a></div><p class="muted">本轮到达容差：'+esc(tolerance)+'。缺失项显示“—”，不套用当前配置。</p></section>'
    distances=[number(g.get('distance_m')) for g in goals if number(g.get('distance_m')) is not None]
    page += '<p><strong>本轮各目标累计行走距离：'+fmt(sum(distances) if distances else None,2)+' m</strong>（里程计轨迹累计，包含中断目标；缺测时可能少计）。</p>'
    dimensions=context.get('hardware',{}).get('simulation',{}).get('scene_dimensions',{})
    labels={'length_front_m':'实验室前侧净长','length_mid_m':'中部净长','depth_main_m':'主体净深',
            'depth_left_m':'左侧净深','corridor_width_m':'走廊净宽','length_m':'场景净长','width_m':'场景净宽'}
    dimension_items=[label+' '+fmt(dimensions[k],2)+' m' for k,label in labels.items()
                     if number(dimensions.get(k)) is not None]
    if dimension_items:
        page += '<p>场景尺寸：'+esc('；'.join(dimension_items))+'。</p><p class="muted">'+esc(context['hardware']['simulation'].get('dimension_basis',''))+'。</p>'
    if is_simulation:
        page += '<p class="muted">用时上行为现实等待时间，下行为仿真时间；速度按仿真时钟计算。电脑运行慢时，现实等待会更长。</p>'
        doors=context.get('hardware',{}).get('simulation',{}).get('doors')
        if doors:
            names={'west_entry':'西门','middle_entry':'中门','east_entry':'东门'}
            states='；'.join(names.get(k,k)+('开启' if v=='open' else '关闭') for k,v in doors['states'].items())
            seed='；随机种子 '+str(doors['seed']) if doors.get('seed') is not None else ''
            page += '<p>门初始状态：'+esc(states+seed)+'。</p>'
    basis='仿真真值（缺少时单独标注）' if truth_goals else '定位估计'
    page += '<section id="goal-results"><h2>每个目标的结果</h2><p class="guide">本轮误差依据：'+basis+'；同时检查位置和朝向。</p>'
    page += '<div class="filterbar" hidden><button type="button" data-filter="all" aria-pressed="true">全部目标</button><button type="button" data-filter="attention" aria-pressed="false">'+('失败 / 真值超差' if truth_goals else '未到达')+'</button><button type="button" data-filter="other" aria-pressed="false">取消 / 换目标 / 中断</button><small>平均速度包含停车等待</small></div>'
    page += '<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in ['目标','系统结果','用时','行走距离','到达误差','平均速度','途中停顿','结束说明'])+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table></div><p class="empty" id="filter-empty" hidden>此类别没有目标记录。</p>'
    if not goals: page += '<p class="empty">本轮未记录到已接受的导航目标。</p>'
    page += '<p class="guide">停顿统计排除已知目标 30 cm 内的调整。日志线索说明结束前发生的现象，不能直接当作根因。</p></section>'
    names=list(dict.fromkeys(g.get('target_name') for g in goals if g.get('target_name')))
    if names:
        page += '<section id="stations"><h2>标定点重复测试</h2><div class="scroll"><table><thead><tr><th>点名</th><th>成功 / 已完成</th><th>其他记录</th><th>成功时位置误差范围 / cm</th><th>成功时朝向误差范围 / °</th></tr></thead><tbody>'
        for name in names:
            completed=[g for g in eligible if g.get('target_name')==name]
            reached=[g for g in completed if g['result']=='succeeded']
            def span(key,scale=1.):
                values=[number(g.get(key)) for g in reached]
                values=[v*scale for v in values if v is not None]
                return fmt(min(values),1)+' ～ '+fmt(max(values),1) if values else '—'
            extras=sum(g.get('target_name')==name for g in goals)-len(completed)
            page += '<tr>'+''.join('<td>'+esc(v)+'</td>' for v in (name,f'{len(reached)} / {len(completed)}',str(extras),
                span('position_error_m',100),span('yaw_error_deg')))+'</tr>'
        page += '</tbody></table></div><p class="guide">误差范围来自成功任务的定位估计，不等于卷尺测得的真实精度；缺失值不当成零。取消、换目标、中断和中途加入归入其他记录。每轮明细见上方目标表。</p></section>'
    def picture(item):
        title,data=item
        return '<figure><img alt="'+esc(title)+'" src="data:image/png;base64,'+data+'"><figcaption>'+esc(title)+'</figcaption></figure>'
    if figures: page += '<section id="trajectory"><h2>机器人走过的路线</h2><p class="guide">查看是否绕远、反复调整，及哪些目标没有完成。</p>'+picture(figures[0])+'</section>'
    page += '<section id="motion-speed"><h2>行走速度趋势</h2><p class="guide">看蓝线即可：高一些表示走得快，接近 0 表示平移很小；原地转向也可能接近 0。</p>'
    if speed_figure: page += picture(speed_figure)
    else: page += '<p class="empty">没有足够的有效速度样本，暂不绘制曲线。</p>'
    page += '<p class="muted">这里只对显示曲线取时间平均，原始 CSV、平均/最高速度和停顿统计保持原口径。短时波动请展开原始速度查看。</p>'
    if peaks: page += '<p class="muted">本轮最高采样平移速度：<strong>'+fmt(max(peaks))+' m/s</strong>（里程计估计，受采样频率影响）。</p>'
    if turn_figure: page += '<details class="goal-detail"><summary>转向速度：向左转还是向右转</summary>'+picture(turn_figure)+'</details>'
    page += '</section>'
    if is_simulation and any(number(g.get('truth_position_error_m')) is not None for g in goals):
        page += '<details class="panel" id="simulation-truth"><summary>定位估计与仿真真值对照 <small>检查机器人是否把位置算偏</small></summary><p class="guide">到达误差：离目标还有多远。定位偏差：机器人认为的位置与仿真真实位置相差多远。</p>'
        if any(number(g.get('truth_position_error_m')) is not None for g in goals):
            page += '<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in ['目标','估计误差 / cm','真值误差 / cm','真值朝向误差 / °','真值终点 (x, y) / m','定位偏差 / cm','真值容差'])+'</tr></thead><tbody>'
            for i,g in enumerate(goals,1):
                pos,loc=number(g.get('truth_position_error_m')),number(g.get('end_localization_error_m'))
                ep=number(g.get('position_error_m'));tx,ty=number(g.get('truth_end_x_m')),number(g.get('truth_end_y_m'))
                endpoint=f'({tx:.3f}, {ty:.3f})' if tx is not None and ty is not None else '—'
                ok='达标' if str(g.get('truth_arrival_ok'))=='1' else ('超出容差' if str(g.get('truth_arrival_ok'))=='0' else '未核验')
                if g.get('result')!='succeeded':ok='结束快照，非到达成绩'
                page += '<tr>'+''.join('<td>'+esc(v)+'</td>' for v in [str(i),fmt(ep*100 if ep is not None else None,1),fmt(pos*100 if pos is not None else None,1),fmt(g.get('truth_yaw_error_deg'),1),endpoint,fmt(loc*100 if loc is not None else None,1),ok])+'</tr>'
            page += '</tbody></table></div>'
        else:
            reason='SLAM 地图没有独立的 world→map 对齐，位置比较留空。' if context.get('truth_reference',{}).get('map_alignment')=='unknown' else '本轮没有保存可配对的真值位置。历史数据不补成零误差。'
            page += '<p>'+esc(reason)+'</p>'
        if truth_figure: page += picture(truth_figure)
        page += '<p class="muted">真值来自仿真物理引擎，与定位按同一时间、同一测量窗口配对，不参与导航。真值定位模式下的零偏差不能证明定位算法精度。</p></details>'
    page += '<details class="panel" id="diagnostics"><summary>详细诊断 <small>原始速度、保护标记、相机与资源</small></summary><p class="guide">这些曲线用于排查问题，不是额外的失败次数。色条同时出现只表示相关线索。</p>'
    if raw_speed_figure: page += '<h3>原始速度来源对照</h3>'+picture(raw_speed_figure)
    if len(figures)>1: page += ''.join(picture(item) for item in figures[1:])
    if not raw_speed_figure and len(figures)<=1: page += '<p>本轮没有可绘制的过程数据。</p>'
    page += '</details>'
    page += '<details class="panel" id="configuration"><summary>本次配置与运行频率 <small>规划器、重规划、控制及地图设置</small></summary>'+setup_html+'<p class="muted">到达容差：'+esc(tolerance)+'。</p></details>'
    control = control_diagnostics_summary(trace)
    if control['sdk_hz'] is not None or control['fsm_ids'] or control['nav2_zeros'] is not None:
        page += '<details class="panel" id="motion-diagnostics"><summary>运动指令诊断 <small>运控编号、发送状态与清零记录</small></summary>'
        if control['sdk_hz'] is not None or control['fsm_ids']:
            modes = '、'.join(str(v) for v in control['fsm_ids']) or '未记录'
            page += '<p>观测到的实机 FSM：'+esc(modes)+'。</p><p>SDK实测调用频率中位数：'+fmt(control['sdk_hz'],1)+' Hz；最慢一次调用：'+fmt(control['call_max_ms'],1)+' ms；最大调用间隔：'+fmt(control['gap_max_ms'],1)+' ms。</p>'
            page += '<p>记录期间新增SDK调用失败：'+fmt(control['errors'],0)+' 次。</p><p class="muted">频率包含零速度调用，是速度发送线程的观测，不是导航控制频率。FSM仅作低频只读观测；本报告不据此认定固件或步态已验证。</p>'
            if control['approval_stops'] is not None:
                page += '<p>输出批准结果过期后停车：'+fmt(control['approval_stops'],0)+' 段。这表示保护检查没有及时更新；具体时段需与状态时间线核对。</p>'
        if control['nav2_zeros'] is not None:
            page += '<p>记录期间新增Nav2发零片段：'+fmt(control['nav2_zeros'],0)+' 段。</p><p class="muted">包含正常到达、等待与故障停车，不等于异常次数。具体清零原因见trace.csv的output_reason；缺失字段不补零。</p>'
        page += '</details>'
    if details: page += '<details class="panel" id="goal-details"><summary>各目标详细记录 <small>路程、等待、恢复与人工备注</small></summary><p class="guide">规划请求包含正常的周期重规划，不是失败次数。</p>'+''.join(details)+'</details>'
    page += (REPORT_TEMPLATES/'report_method.html').read_text(encoding='utf-8')
    if manual_errors: page += '<p>人工实测平均位置误差：'+fmt(statistics.mean(manual_errors),1)+' cm，'+str(len(manual_errors))+' 个有效样本。</p>'
    if warnings:page += '<h3>本轮记录说明</h3><ul>'+''.join('<li>'+esc(x)+'</li>' for x in warnings)+'</ul>'
    page += '<p class="muted">长测试图表可能抽稀，失败原因检查完整过程数据。相机 FPS 不是 RViz 渲染帧率；历史配置缺失时不使用当前参数补齐。</p></details>'
    page += '<footer><p class="data-links"><a href="goals.csv">下载每个目标的数据 CSV</a><a href="trace.csv">下载过程数据 CSV</a><a href="#overview">返回概况</a></p><p>报告可离线查看。人工实测误差、碰撞、接管和备注可补填 goals.csv，再重新生成。版本与原始配置保存在本报告内。</p></footer>'
    page += (REPORT_TEMPLATES/'report_script.html').read_text(encoding='utf-8')
    page += '<script id="evaluation-context" type="application/json">'+payload+'</script></main></body></html>'
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory,
                                     prefix='.report-', suffix='.tmp', delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(page)
    try:
        temporary.replace(directory / 'report.html')
    finally:
        temporary.unlink(missing_ok=True)
    return directory / 'report.html'


