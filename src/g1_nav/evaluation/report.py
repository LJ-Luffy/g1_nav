"""Build one offline report from the recorded goal and process data."""
import base64
import csv
from datetime import datetime
from html import escape
import io
import json
import math
from pathlib import Path
import statistics
import tempfile

from g1_nav.paths import REPORT_TEMPLATES
from g1_nav.evaluation.schema import MODE_NAMES, RESULT_NAMES
from g1_nav.evaluation.metrics import (add_failure_evidence, context_from_report,
    control_diagnostics_summary, digest, goal_end_reason, load_csv, number,
    report_setup, trace_file, validate_arrival_result)


# Older runs retain their original mode, time and ground-truth fields.
SIMULATION_MODES = ('gazebo', 'mujoco')
PLANNER_NAMES = {
    'smac_2d': 'Smac 2D',
    'SmacPlanner2D': 'Smac 2D',
    'navfn': 'NavFn',
    'NavfnPlanner': 'NavFn',
    'mppi': 'MPPI',
    'MPPIController': 'MPPI',
    'rpp': 'RPP',
    'RegulatedPurePursuitController': 'RPP',
}
GOAL_COLUMNS = ('目标', '结果', '用时', '路程', '位置误差', '朝向误差', '结束说明', '明细')


def esc(value):
    return escape(str(value))


def format_value(value, unit='', digits=1):
    value = number(value)
    if value is None:
        return '—'
    return f'{value:.{digits}f}{unit}'


def scale(value, factor):
    value = number(value)
    return value * factor if value is not None else None


def values(rows, key):
    return [value for row in rows if (value := number(row.get(key))) is not None]


def context_script(context):
    data = json.dumps(context, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    return '<script id="evaluation-context" type="application/json">'+data.replace('<', '\\u003c')+'</script>'


def write_html(directory, page):
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory,
                                     prefix='.report-', suffix='.tmp', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(page)
            stream.close()
            return temporary.replace(Path(directory) / 'report.html')
        finally:
            temporary.unlink(missing_ok=True)


def basic_report(directory, context, message='记录进行中，导航结束后生成报告。'):
    write_html(directory, '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>导航报告</title>'
        '<h1>导航报告</h1><p>'+esc(message)+'</p>'+context_script(context)+'</html>')


def arrival_cells(goal, is_simulation):
    if goal.get('result') not in ('succeeded', 'inconsistent_success'):
        return ('—', '—')
    estimate = scale(goal.get('position_error_m'), 100), number(goal.get('yaw_error_deg'))
    if is_simulation:
        observed = scale(goal.get('truth_position_error_m'), 100), number(goal.get('truth_yaw_error_deg'))
        source = '仿真真值'
    else:
        observed = number(goal.get('manual_position_error_cm')), number(goal.get('manual_yaw_error_deg'))
        source = '独立实测'
    cells = []
    for measured, fallback, unit in zip(observed, estimate, (' cm', '°')):
        if measured is not None and measured >= 0:
            error, basis = measured, source
        else:
            error, basis = fallback, '定位估计'
        cells.append('<strong>'+format_value(error, unit)+'</strong><small>'+basis+'</small>'
                     if error is not None and error >= 0 else '—')
    return tuple(cells)


def needs_attention(goal, is_simulation):
    return goal.get('result') in ('failed', 'inconsistent_success') or (
        is_simulation and goal.get('result') == 'succeeded' and str(goal.get('truth_arrival_ok')) == '0')


def position_errors(success, is_simulation):
    if is_simulation:
        independent = [100*v for v in values(success, 'truth_position_error_m') if v >= 0]
        basis = '仿真真值'
    else:
        independent = [v for v in values(success, 'manual_position_error_cm') if v >= 0]
        basis = '独立实测'
    if independent:
        return independent, basis
    return [100*v for v in values(success, 'position_error_m') if v >= 0], '定位估计'


def map_image(map_info, warnings):
    """Keep the verified background available for future report regeneration."""
    from PIL import Image
    if map_info.get('snapshot_png') and map_info.get('source_size'):
        image = Image.open(io.BytesIO(base64.b64decode(map_info['snapshot_png'])))
        return image, map_info['source_size']
    path = Path(map_info.get('image', ''))
    if not path.is_file() or digest(path) != map_info.get('sha256'):
        if map_info:
            warnings.append('地图背景不可用，轨迹按坐标绘制。')
        return None, None
    with Image.open(path) as original:
        size = original.size
        image = original.convert('L')
    image.thumbnail((900, 900))
    png = io.BytesIO()
    image.save(png, 'PNG', optimize=True)
    map_info.update(snapshot_png=base64.b64encode(png.getvalue()).decode('ascii'), source_size=list(size))
    return image, size


def trajectory_png(trace, goals, context, warnings):
    """Draw estimated and available truth paths over the complete map."""
    if not trace or not goals:
        return None
    from matplotlib import patheffects
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator
    from matplotlib.transforms import Affine2D, offset_copy
    from PIL import Image

    times = [number(row.get('t_s')) for row in trace]
    intervals = [b-a for a, b in zip(times, times[1:]) if a is not None and b is not None and b > a]
    gap_limit = max(.6, 3*statistics.median(intervals)) if intervals else .6
    goal_ids = {goal.get('goal_id') for goal in goals if goal.get('goal_id')}
    has_associated_pose = any(row.get('goal_id') in goal_ids for row in trace)
    active = [not has_associated_pose or row.get('goal_id') in goal_ids for row in trace]
    is_simulation = context.get('mode') in SIMULATION_MODES
    figure = Figure(figsize=(8.8, 4.55), dpi=110, facecolor='#ffffff')
    canvas = FigureCanvasAgg(figure)
    ax = figure.add_subplot()
    points = []
    legend = []

    def draw_path(x_key, y_key, valid_key, color, style, label):
        xs, ys = [], []
        observed = []
        for i, row in enumerate(trace):
            x, y = number(row.get(x_key)), number(row.get(y_key))
            prev_t, t = (times[i-1] if i else None), times[i]
            if i and (row.get('goal_id') != trace[i-1].get('goal_id')
                      or (t is not None and prev_t is not None and not 0 < t-prev_t <= gap_limit)):
                xs.append(math.nan)
                ys.append(math.nan)
            if not active[i] or x is None or y is None or (valid_key in row and number(row[valid_key]) != 1):
                xs.append(math.nan)
                ys.append(math.nan)
                continue
            xs.append(x)
            ys.append(y)
            observed.append((x, y))
        if observed:
            primary = style == '-'
            line, = ax.plot(xs, ys, style, color=color, linewidth=2.6 if primary else 1.2,
                           marker='.' if len(observed) == 1 else None, zorder=3 if primary else 3.1)
            if primary:
                line.set_path_effects([patheffects.withStroke(linewidth=4, foreground='white')])
            legend.append(('line' if primary else 'dash', color, label))
            points.extend(observed)
        return observed

    estimate = draw_path('x_m', 'y_m', 'pose_valid', '#106bad', '-', '定位轨迹')
    truth = draw_path('truth_x_m', 'truth_y_m', 'truth_pose_valid', '#2e9d76', '--', '真值轨迹') if is_simulation else []
    if not points:
        return None

    map_info = context.get('map') or {}
    map_corners = []
    try:
        image, size = map_image(map_info, warnings)
        if image is not None:
            width, height = size
            resolution = map_info['resolution']
            ox, oy, yaw = map_info['origin']
            ax.imshow(image.convert('L'), cmap='gray', vmin=0, vmax=255, alpha=.42, origin='upper',
                      extent=(0, width*resolution, 0, height*resolution),
                      transform=Affine2D().rotate(yaw).translate(ox, oy) + ax.transData)
            transform = Affine2D().rotate(yaw).translate(ox, oy)
            map_corners = transform.transform([(0, 0), (width*resolution, 0),
                                                (width*resolution, height*resolution), (0, height*resolution)]).tolist()
    except (OSError, TypeError, ValueError, KeyError):
        warnings.append('地图背景读取失败，轨迹按坐标绘制。')
    targets = {}
    for index, goal in enumerate(goals, 1):
        x, y = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
        if x is None or y is None:
            continue
        category = 2 if needs_attention(goal, is_simulation) else int(goal.get('result') == 'succeeded')
        indices, strongest = targets.setdefault((x, y), ([], category))
        indices.append(index)
        targets[(x, y)] = indices, max(category, strongest)
        points.append((x, y))

    x, y = zip(*(points + map_corners))
    span_x, span_y = max(x)-min(x), max(y)-min(y)
    padding = max(.2, .02 * max(span_x, span_y)) if map_corners else max(.65, .11 * max(span_x, span_y))
    if map_corners:
        figure.set_size_inches(8.8, min(8.8, max(4.55, 8.8 * (span_y+2*padding)/(span_x+2*padding))))
    ax.set(xlim=(min(x)-padding, max(x)+padding), ylim=(min(y)-padding, max(y)+padding),
           aspect='equal', xlabel='x / m', ylabel='y / m')
    figure.subplots_adjust(left=.10, right=.98, bottom=.13, top=.98)
    ax.apply_aspect()
    pixels_per_meter = ax.transData.get_affine().get_matrix()[0, 0]
    nearby = 22 / pixels_per_meter
    for category, kind, marker, color, label in (
        (0, 'other', 'o', '#a46a18', '取消、换目标或中断'),
        (1, 'goal', 'D', '#294a64', '到达目标'),
        (2, 'failure', 'X', '#c03a36', '失败或超差目标'),
    ):
        selected = [xy for xy, (_, status) in targets.items() if status == category]
        if selected:
            xs, ys = zip(*selected)
            ax.scatter(xs, ys, s=56, marker=marker, facecolor=color, edgecolor='white', linewidth=1.1, zorder=5)
            legend.append((kind, color, label))

    # Endpoints belong to one recorded path. Prefer the series shown as the
    # primary line so missing truth at the start cannot switch frames midway.
    endpoint_path = estimate or truth
    for xy, kind, marker, color, label in (
        (endpoint_path[0], 'start', '^', '#236735', '轨迹起点'),
        (endpoint_path[-1], 'end', 's', '#7642a1', '轨迹终点'),
    ):
        dx = dy = 0
        if (math.dist(endpoint_path[0], endpoint_path[-1]) < nearby
                or any(math.dist(xy, target) < nearby for target in targets)):
            dx, dy = (-11 if kind == 'start' else 11), -10
            ax.annotate('', xy, xytext=(dx, dy), textcoords='offset points',
                        arrowprops=dict(arrowstyle='-', color=color, lw=.85), zorder=5.5)
        at = offset_copy(ax.transData, units='points', x=dx, y=dy, fig=figure)
        ax.scatter(*xy, s=68, marker=marker, facecolor=color, edgecolor='white', linewidth=1.3,
                   zorder=6, transform=at)
        legend.append((kind, color, label))

    if len(targets) <= 22:
        labels = {}
        for xy, (indices, _) in targets.items():
            anchor = next((point for point in labels if math.dist(point, xy) < nearby), xy)
            labels.setdefault(anchor, []).extend(indices)
        for (x, y), indices in labels.items():
            indices.sort()
            label = '/'.join(map(str, indices)) if len(indices) <= 4 else f'{indices[0]}…{indices[-1]}'
            ax.annotate(label, (x, y), xytext=(7, 7), textcoords='offset points', fontsize=8.6,
                        fontweight='semibold', color='#22384b', zorder=7,
                        bbox=dict(boxstyle='round,pad=.19', facecolor='white', edgecolor='#d4dfe7', linewidth=.6))

    ax.xaxis.set_major_locator(MaxNLocator(nbins=9))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=8))
    ax.tick_params(labelsize=9, colors='#506373', length=3)
    ax.xaxis.label.set_color('#506373')
    ax.yaxis.label.set_color('#506373')
    for spine in ax.spines.values():
        spine.set_color('#cbd5de')
    ax.grid(color='#dce4ea', alpha=.47, linewidth=.65)
    buffer = io.BytesIO()
    canvas.print_png(buffer)
    buffer.seek(0)
    compact = io.BytesIO()
    with Image.open(buffer) as rendered:
        rendered.convert('RGB').save(compact, 'PNG', optimize=True)
    return base64.b64encode(compact.getvalue()).decode('ascii'), legend


def detail_rows(pairs):
    return ''.join('<dt>'+esc(label)+'</dt><dd>'+esc(value)+'</dd>'
                   for label, value in pairs if value not in (None, '', '—'))


def goal_details(goal, is_simulation):
    fields = [
        ('平均速度', 'mean_speed_mps', ' m/s', 2),
        ('最高采样速度', 'max_speed_mps', ' m/s', 2),
        ('途中停顿', 'pause_count', ' 次', 0),
        ('累计停顿', 'pause_time_s', ' s', 1),
        ('保护停车', 'guard_stop_count', ' 次', 0),
        ('恢复次数', 'recoveries', ' 次', 0),
        ('实测位置误差', 'manual_position_error_cm', ' cm', 1),
        ('实测朝向误差', 'manual_yaw_error_deg', '°', 1),
        ('人工确认碰撞', 'manual_collision_count', ' 次', 0),
        ('人工接管', 'manual_takeover_count', ' 次', 0),
    ]
    pairs = [(label, format_value(goal.get(key), unit, digits)) for label, key, unit, digits in fields]
    if is_simulation:
        pairs.extend([
            ('估计位置误差', format_value(scale(goal.get('position_error_m'), 100), ' cm')),
            ('估计朝向误差', format_value(goal.get('yaw_error_deg'), '°')),
            ('终点定位偏差', format_value(scale(goal.get('end_localization_error_m'), 100), ' cm')),
        ])
    pairs.append(('备注', goal.get('manual_note')))
    return detail_rows(pairs)


def goal_table(goals, config, is_simulation):
    if not goals:
        return '<p class="empty">本轮未记录到已接受的导航目标。</p>', 0
    rows, counts = [], dict(success=0, attention=0, other=0)
    for index, goal in enumerate(goals, 1):
        result = goal.get('result')
        reason, _ = goal_end_reason(goal, config)
        truth_bad = is_simulation and result == 'succeeded' and str(goal.get('truth_arrival_ok')) == '0'
        attention = needs_attention(goal, is_simulation)
        partial = goal.get('partial') == '1'
        category = 'other' if partial else 'attention' if attention else 'success' if result == 'succeeded' else 'other'
        counts[category] += 1
        badge = 'bad' if attention else 'good' if result == 'succeeded' and not partial else 'neutral'
        label = RESULT_NAMES.get(result, result or '未记录')
        sublabel = ''
        if truth_bad:
            label, sublabel = '真值超出容差', '系统成功'
            navigation = config.get('navigation', {})
            limits = [
                (scale(goal.get('truth_position_error_m'), 100), scale(navigation.get('xy_goal_tolerance'), 100), '位置', ' cm'),
                (number(goal.get('truth_yaw_error_deg')), scale(navigation.get('yaw_goal_tolerance'), 180/math.pi), '朝向', '°'),
            ]
            reason = ' · '.join(f'{name}超过 {format_value(limit, unit)}' for measured, limit, name, unit in limits
                                if measured is not None and limit is not None and measured > limit)
        elif result == 'inconsistent_success':
            label, sublabel = '未到达', '系统报成功'
        elif result == 'replaced' and '快照已在容差内' not in reason:
            reason = '切换至新目标'
        status = '<span class="badge '+badge+'">'+esc(label)+'</span>'
        if sublabel:
            status += '<small>'+esc(sublabel)+'</small>'
        if partial:
            status += '<small>中途加入记录</small>'

        name = f'{index} · {goal["target_name"]}' if goal.get('target_name') else f'目标 {index}'
        gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
        target_note = f'({gx:.2f}, {gy:.2f}) m' if gx is not None and gy is not None else ''
        if goal.get('target_name') and goal.get('target_cycle'):
            target_note = f'第 {goal["target_cycle"]} 轮' + (' · '+target_note if target_note else '')
        if not target_note and goal.get('action') == 'navigate_through_poses':
            target_note = '多点任务'
        target = '<strong>'+esc(name)+'</strong>'
        if target_note:
            target += '<small>'+esc(target_note)+'</small>'
        details = goal_details(goal, is_simulation)
        detail_cell, detail_row = '—', ''
        if details:
            id_ = f'goal-detail-{index}'
            detail_cell = ('<button type="button" class="detail-toggle" aria-expanded="false" '
                           f'aria-controls="{id_}" aria-label="展开目标 {index} 的明细" hidden>展开</button>')
            detail_row = (f'<tr id="{id_}" class="detail-row" hidden><td colspan="{len(GOAL_COLUMNS)}">'
                          '<dl>'+details+'</dl></td></tr>')

        duration = format_value(goal.get('duration_s'), ' s')
        sim = number(goal.get('sim_duration_s'))
        if is_simulation and sim is not None:
            if duration != '—':
                duration = '现实 '+duration
            duration += '<small>仿真 '+format_value(sim, ' s')+'</small>'
        cells = (target, status, duration, format_value(goal.get('distance_m'), ' m', 2),
                 *arrival_cells(goal, is_simulation), esc(reason or '—'), detail_cell)
        rows.append('<tr data-result="'+category+'">'+''.join(
            '<td data-label="'+column+'">'+value+'</td>' for column, value in zip(GOAL_COLUMNS, cells))+'</tr>'+detail_row)

    filters = ''
    if len(goals) > 1 and (counts['attention'] or counts['other']):
        tabs = [('all', f'全部 {len(goals)}'), ('attention', f'需关注 {counts["attention"]}'),
                ('other', f'其他 {counts["other"]}')]
        filters = '<div class="filterbar" aria-label="筛选目标" hidden>'+''.join(
            f'<button type="button" data-filter="{key}" aria-pressed="{str(key == "all").lower()}">{label}</button>'
            for key, label in tabs if key == 'all' or counts[key])+'</div>'
    headings = ''.join(f'<th scope="col">{label}</th>' for label in GOAL_COLUMNS)
    table = ('<div class="table-wrap"><table class="goals"><thead><tr>'+headings+
             '</tr></thead><tbody>'+''.join(rows)+'</tbody></table></div>')
    return filters+table, counts['attention']


def stations_summary(goals, eligible, is_simulation):
    names = list(dict.fromkeys(goal['target_name'] for goal in goals if goal.get('target_name')))
    if not names:
        return ''
    rows = []
    for name in names:
        completed = [goal for goal in eligible if goal.get('target_name') == name]
        reached = [goal for goal in completed if goal.get('result') == 'succeeded']
        positions, source = position_errors(reached, is_simulation)
        error_range = f'{min(positions):.1f} ～ {max(positions):.1f}' if positions else '—'
        others = sum(goal.get('target_name') == name for goal in goals) - len(completed)
        rows.append('<tr><td>'+esc(name)+'</td><td>'+f'{len(reached)} / {len(completed)}'+
                    '</td><td>'+str(others)+'</td><td>'+error_range+
                    (f'<small>{source}</small>' if positions else '')+'</td></tr>')
    return ('<details class="panel" id="stations"><summary>标定点汇总</summary><div class="table-wrap"><table>'
            '<thead><tr><th>点名</th><th>成功 / 已完成</th><th>其他</th><th>位置误差范围 / cm</th></tr></thead>'
            '<tbody>'+''.join(rows)+'</tbody></table></div></details>')


def planner_name(value):
    if not value:
        return '未记录'
    short = value.replace('::', '/').split('/')[-1]
    return PLANNER_NAMES.get(short, short)


def report_settings(context, config):
    setup = report_setup(context)
    context['navigation_setup'] = setup
    global_planner = planner_name(setup.get('global_planner'))
    local_planner = planner_name(setup.get('local_planner'))
    frequencies = setup.get('frequencies', {})
    single = format_value(frequencies.get('replan_single'), ' Hz')
    multiple = format_value(frequencies.get('replan_multiple'), ' Hz')
    replan = single if single == multiple else f'单点 {single} · 多点 {multiple}'
    nav = config.get('navigation', {})
    xy = format_value(scale(nav.get('xy_goal_tolerance'), 100), ' cm')
    yaw = format_value(scale(nav.get('yaw_goal_tolerance'), 180/math.pi), '°')
    pairs = [
        ('路线重规划', replan), ('局部控制', format_value(frequencies.get('controller'), ' Hz')),
        ('速度平滑', format_value(frequencies.get('smoother'), ' Hz')),
        ('局部地图', '更新 '+format_value(frequencies.get('local_update_frequency'), ' Hz')+
                    ' · 发布 '+format_value(frequencies.get('local_publish_frequency'), ' Hz')),
        ('全局地图', '更新 '+format_value(frequencies.get('global_update_frequency'), ' Hz')+
                    ' · 发布 '+format_value(frequencies.get('global_publish_frequency'), ' Hz')),
        ('到达容差', '位置 '+xy+' · 朝向 '+yaw),
    ]
    simulation = config.get('simulation', {})
    dimensions = simulation.get('scene_dimensions') or {}
    labels = {'length_front_m':'实验室前侧净长', 'length_mid_m':'中部净长', 'depth_main_m':'主体净深',
              'depth_left_m':'左侧净深', 'corridor_width_m':'走廊净宽', 'length_m':'场景净长', 'width_m':'场景净宽'}
    sizes = ' · '.join(label+' '+format_value(dimensions[key], ' m', 2) for key, label in labels.items()
                       if number(dimensions.get(key)) is not None)
    if sizes:
        pairs.append(('场景尺寸', sizes))
    doors = simulation.get('doors') or {}
    if doors.get('states'):
        labels = {'west_entry': '西门', 'middle_entry': '中门', 'east_entry': '东门'}
        states = [labels.get(key, key)+({'open': '开启', 'closed': '关闭'}.get(value, '未记录'))
                  for key, value in doors['states'].items()]
        if doors.get('seed') is not None:
            states.append('随机种子 '+str(doors['seed']))
        pairs.append(('门初始状态', ' · '.join(states)))
    construction = context.get('map_construction') or {}
    if construction.get('method') == 'measured_keyframes_registered_to_static_scene':
        pairs.append(('仿真地图', '场景几何校准图'))
    return ('<details class="panel"><summary>本轮配置 <small>'+esc(global_planner+' + '+local_planner)+
            '</small></summary><dl>'+detail_rows(pairs)+'</dl></details>')


def report_diagnostics(goals, trace, context, warnings):
    speeds = values(goals, 'mean_speed_mps')
    peaks = values(goals, 'max_speed_mps')
    pauses = values(goals, 'pause_count')
    durations = values(goals, 'pause_time_s')
    pairs = [
        ('各目标平均速度', format_value(statistics.mean(speeds) if speeds else None, ' m/s', 2)),
        ('最高采样速度', format_value(max(peaks, default=None), ' m/s', 2)),
        ('途中停顿次数', format_value(sum(pauses) if pauses else None, ' 次', 0)),
        ('累计停顿时间', format_value(sum(durations) if durations else None, ' s')),
    ]
    if context.get('mode') == 'hardware':
        control = control_diagnostics_summary(trace)
        pairs.extend([
            ('SDK 调用频率中位数', format_value(control['sdk_hz'], ' Hz')),
            ('SDK 最慢调用', format_value(control['call_max_ms'], ' ms')),
            ('SDK 调用失败', format_value(control['errors'], ' 次', 0)),
        ])
    details = detail_rows(pairs)
    messages = ''.join('<li>'+esc(warning)+'</li>' for warning in dict.fromkeys(warnings))
    if not details and not messages:
        return ''
    return ('<details class="panel"><summary>诊断摘要</summary>'+
            ('<dl>'+details+'</dl>' if details else '')+
            ('<ul class="notes">'+messages+'</ul>' if messages else '')+'</details>')


def build_report(directory, context=None):
    """Render the recorded run without changing any raw measurements."""
    directory = Path(directory).resolve()
    existing = directory / 'report.html'
    if context is None:
        context = context_from_report(existing) if existing.is_file() else {}
    config = context.get('hardware', {})
    is_simulation = context.get('mode') in SIMULATION_MODES
    warnings = list(context.get('warnings', []))
    goals = load_csv(directory / 'goals.csv')
    for goal in goals:
        validate_arrival_result(goal, config)
    try:
        add_failure_evidence(goals, directory, context)
    except (OSError, EOFError, csv.Error):
        warnings.append('过程文件读取失败，目标表采用已记录的结束状态。')
    path = trace_file(directory)
    trace, chart = [], None
    try:
        if goals:
            trace = load_csv(path, limit=2500)
            chart = trajectory_png(trace, goals, context, warnings)
    except (ImportError, OSError, EOFError, ValueError, csv.Error) as error:
        warnings.append('轨迹暂不可用。'+str(error))

    eligible = [g for g in goals if g.get('partial') != '1'
                and g.get('result') in ('succeeded', 'failed', 'inconsistent_success')]
    success = [g for g in eligible if g.get('result') == 'succeeded']
    failed, other = len(eligible)-len(success), len(goals)-len(eligible)
    rate = f'{100*len(success)/len(eligible):.1f}%' if eligible else '—'
    errors, basis = position_errors(success, is_simulation)
    error_value = format_value(statistics.mean(errors), ' cm') if errors else '—'
    error_note = f'{basis} · {len(errors)} 点 · 最大 {format_value(max(errors), " cm")}' if errors else '暂无有效终点'
    distances, durations, simulated = (values(goals, key) for key in ('distance_m', 'duration_s', 'sim_duration_s'))
    durations_note = '各目标现实用时合计'
    if is_simulation and simulated:
        durations_note = '仿真 '+format_value(sum(simulated), ' s')
        paired = [(real, sim) for goal in goals
                  if (real := number(goal.get('duration_s'))) is not None and real > 0
                  and (sim := number(goal.get('sim_duration_s'))) is not None and sim >= 0]
        if paired:
            real, sim = map(sum, zip(*paired))
            durations_note += f' · 实时倍率 {sim/real:.2f}×'
    cards = [
        ('系统成功率', rate, f'{len(success)} 个成功，{failed} 个未到达' if eligible else '无已完成目标'),
        ('平均到达位置误差', error_value, error_note),
        ('行走距离', format_value(sum(distances) if distances else None, ' m', 2), '各目标里程合计'),
        ('现实用时' if is_simulation else '任务用时',
         format_value(sum(durations) if durations else None, ' s'), durations_note),
    ]
    table, attention = goal_table(goals, config, is_simulation)
    settings = report_settings(context, config)
    mode = MODE_NAMES.get(context.get('mode'), '导航记录')
    if context.get('wireless_session'):
        mode = 'PC2 无线 · '+mode
    started = context.get('started_at', '')
    try:
        started = datetime.fromisoformat(started).strftime('%Y-%m-%d %H:%M:%S')
    except (TypeError, ValueError):
        pass
    headline = ' · '.join(str(item) for item in (mode, context.get('map_name'), started) if item)
    page = [(REPORT_TEMPLATES/'report_head.html').read_text(encoding='utf-8'),
            '<header><h1>导航报告</h1><p class="session">'+esc(headline)+'</p></header>',
            '<div class="cards">']
    for label, value, hint in cards:
        page.append('<div class="card"><span>'+label+'</span><strong>'+value+'</strong><small>'+hint+'</small></div>')
    page.append('</div>')
    notes = []
    if is_simulation:
        checked = [goal for goal in success if str(goal.get('truth_arrival_ok')) in ('0', '1')]
        passed = sum(str(goal.get('truth_arrival_ok')) == '1' for goal in checked)
        if checked:
            css = ' class="attention-count"' if passed < len(checked) else ''
            notes.append(f'<strong{css}>真值达标 {passed} / {len(checked)}</strong>')
        if success and len(checked) < len(success):
            notes.append(f'{len(success)-len(checked)} 个成功目标缺少完整真值')
    if other:
        notes.append(f'{other} 个取消、换目标或中断等记录')
    if notes:
        page.append('<p class="summary-note">'+' · '.join(notes)+'</p>')

    notices = []
    if not context.get('finished_at'):
        notices.append('当前为记录快照')
    if context.get('recording_error') or context.get('dropped_samples') or context.get('trace_limit_reached'):
        notices.append('记录不完整')
    if context.get('unmatched_goal_pose_requests'):
        notices.append(f'{context["unmatched_goal_pose_requests"]} 次目标请求未关联到导航任务')
    failure = context.get('simulation_failure') or {}
    if failure:
        reason = {'pedestrian_contact': '接触行人', 'obstacle_contact': '接触障碍物',
                  'fallen_or_invalid_state': '跌倒或物理状态异常'}.get(failure.get('reason'), '物理状态异常')
        notices.append('仿真终止 · '+reason)
    trial = context.get('simulation_test') or {}
    if trial and not trial.get('action_sequence_completed'):
        notices.append('目标序列未完成 · '+str(trial.get('error') or '测试中断'))
    if notices:
        page.append('<p class="notice">'+esc(' · '.join(notices))+'</p>')

    page.append('<section aria-labelledby="goals-heading"><div class="section-title"><h2 id="goals-heading">目标结果</h2>')
    if attention:
        page.append(f'<span class="attention-count">{attention} 项需关注</span>')
    page.extend(['</div>', table, '</section>'])
    if chart:
        png, legend = chart
        caption = ''.join(f'<span><i aria-hidden="true" class="plot-{kind}" style="--series:{color}"></i>{label}</span>'
                          for kind, color, label in legend)
        page.append('<section aria-labelledby="route-heading"><h2 id="route-heading">行走轨迹</h2>'
                    '<figure><img alt="完整地图上的行走轨迹，编号对应目标表" src="data:image/png;base64,'+png+
                    '"><figcaption>'+caption+'</figcaption></figure></section>')
    page.extend([stations_summary(goals, eligible, is_simulation), settings,
                 report_diagnostics(goals, trace, context, warnings)])
    links = []
    if (directory/'goals.csv').is_file():
        links.append('<a href="goals.csv">目标 CSV</a>')
    if path.is_file():
        label = '过程 CSV（压缩）' if path.suffix == '.gz' else '过程 CSV'
        links.append(f'<a href="{path.name}">{label}</a>')
    page.extend(['<footer>', (REPORT_TEMPLATES/'report_method.html').read_text(encoding='utf-8'),
                 '<div class="data-links">' + ''.join(links) + '</div></footer>',
                 (REPORT_TEMPLATES/'report_script.html').read_text(encoding='utf-8'),
                 context_script(context), '</main></body></html>'])
    return write_html(directory, ''.join(page))
