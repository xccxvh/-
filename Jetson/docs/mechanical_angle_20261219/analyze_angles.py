"""直轨读尺分析。只使用现场记录和回读 CSV，不接触串口。"""
import argparse
import csv
import math
from pathlib import Path

PLANS = {'A': (1324, 1280, 1236, 1280, 1324),
         'B': (1324, 1368, 1412, 1368, 1324)}


def angle(left, right, distance, division):
    """单位 mm。三个读数各放宽半格，遍历边界使负角和接近水平时也适用。"""
    if left is None or right is None:
        return None
    if (not all(map(math.isfinite, (left, right, distance, division)))
            or not distance > division / 2 > 0):
        raise ValueError('检查高度、水平投影间距及最小刻度')
    dh = left - right
    bounds = [math.degrees(math.atan2(h, d))
              for h in (dh - division, dh + division)
              for d in (distance - division / 2, distance + division / 2)]
    return math.degrees(math.atan2(dh, distance)), min(bounds), max(bounds)


def zero(x, a, y, b):
    """只对分度误差下仍严格异号的相邻点插值，不能用单侧数据推算行程外水平点。"""
    if a and b and (a[1] > 0 > b[2] or b[1] > 0 > a[2]):
        return x - a[0] * (y - x) / (b[0] - a[0])


def readback(rows, group, offset=0):
    """跟踪 run_remote 发包的档序和序号。回中必须在 STOP 请求后有新回读。"""
    plan = PLANS[group][offset:]
    outputs = [None] * len(plan)
    index = -1
    sequences = set()
    requested = centered = aborted = confirmed = False
    for row in rows:
        event = row['event']
        if event == 'tx':
            i, target = int(row['plateau_index']), int(row['target_pwm_ticks'])
            if (requested or i not in (index, index + 1) or i >= len(plan)
                    or target != (1324 if i == -1 else plan[i])):
                raise ValueError('扫描次序不匹配，请检查组别和实验文件')
            if i != index:
                sequences.clear()
                index = i
            sequences.add(row['command_seq'])
        elif event == 'remote':
            output = int(row['output_pwm_ticks'])
            if requested:
                centered = row['remote_enabled'] == '0' and output == 1324
            elif index >= 0 and row['command_seq'] in sequences:
                if (row['remote_enabled'] == '1' and row['result'] == '0'
                        and int(row['target_pwm_ticks']) == plan[index] == output):
                    outputs[index] = output
        elif event == 'abort':
            aborted = True
        elif event == 'stop_requested':
            requested = True
            centered = confirmed = False
        elif event in ('stop_confirmed', 'stop_unconfirmed'):
            confirmed = event == 'stop_confirmed' and requested and centered
    status = 'confirmed' if confirmed and centered else 'unconfirmed'
    return outputs, ('aborted_' if aborted else '') + status


def load(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def segments(folder):
    """按试次映射到全组档号。允许中断后从下一未测档续测，不跨文件拼接时间或序号。"""
    logs = {}
    for row in load(folder / 'scan_map.csv'):
        side, g, trial = row['side'], row['group'], row['trial']
        offset, count = int(row['start']), int(row['count'])
        if side not in ('left', 'right') or offset < 0 or count < 1 or offset + count > len(PLANS[g]):
            raise ValueError('无效扫描片段')
        files = list((folder / trial).glob('experiment_host_scan_*.csv'))
        if files:
            path, = files
            ticks, status = readback(load(path), g, offset)
        else:
            ticks, status = [None]*count, 'missing'
        for j in range(count):
            key = (side, g, offset + j)
            if key in logs:
                raise ValueError('重复指定扫描档位')
            logs[key] = (ticks[j], status, trial)
    # 两次操作间保持 1324。B 由 1368 开始时，沿用 A 末档，不能算第二次独立测量。
    for side in ('left', 'right'):
        if (side, 'B', 1) in logs and (side, 'A', 4) in logs:
            logs.setdefault((side, 'B', 0), logs[side, 'A', 4])
    return logs


def analyze(folder):
    """保留十个计划档及独立手动点。右端固定时以独立字段追溯该基准，不生成右端回读。"""
    manual, = load(folder / 'manual.csv')
    d, scale = float(manual['D_mm']), float(manual['division_mm'])
    fixed = manual.get('fixed_right_mm')
    readings = load(folder / 'heights.csv')
    expected = [(g, i, t) for g, plan in PLANS.items() for i, t in enumerate(plan)]
    if [(r['group'], int(r['index']), int(r['ticks'])) for r in readings] != expected:
        raise ValueError('请保留每组原始顺序，缺测高度留空')
    logs = segments(folder)
    result = []
    def add(g, i, ticks, approach, left, right, left_out, right_out, status):
        values = angle(left, right, d, scale)
        result.append(dict(group=g, index=i, ticks=ticks, approach=approach,
                           left_mm=left, right_mm=right, D_mm=d, division_mm=scale,
                           left_output_ticks=left_out, right_output_ticks=right_out,
                           angle_deg=values and values[0], low_deg=values and values[1],
                           high_deg=values and values[2], status=status))

    add('manual', None, int(manual['lcd_ticks']), 'unknown', float(manual['hL_mm']),
        float(manual['hR_mm']), None, None, 'lcd')
    for (g, i, tick), row in zip(expected, readings):
        left, right = [float(row[k]) if row[k] else None for k in ('left_mm', 'right_mm')]
        approach = 'start' if i == 0 else ('up' if tick > PLANS[g][i-1] else 'down')
        l, r = [logs.get((side, g, i), (None, 'missing', '')) for side in ('left', 'right')]
        stopped = ('confirmed', 'aborted_confirmed')
        paired = l[0] == r[0] == tick and l[1] in stopped and r[1] in stopped
        status = 'paired' if paired else 'unchecked'
        if fixed:
            if right is not None or r[2]:
                raise ValueError('固定右高不能与独立右侧测量混用')
            right = float(fixed)
            status = 'fixed_right' if l[0] == tick and l[1] in stopped else 'unchecked'
        if None in (left, right):
            status = 'missing_height'
        add(g, i, tick, approach, left, right, l[0], r[0], status)
        result[-1].update(left_trial=l[2], right_trial=r[2])
    result[0].update(left_trial='manual', right_trial='manual')
    # 两组共用同一中位回读时，两行必须来自同一次读尺，避免混入其他次的高度。
    for side in ('left', 'right'):
        end, start = result[5], result[6]
        trial, height = side + '_trial', side + '_mm'
        if end[trial] and end[trial] == start[trial] and end[height] != start[height]:
            raise ValueError('共用中位的两次记录高度不一致')
    return result, logs


def metrics(rows):
    """往返分开计算中心附近斜率、回程相对去程角差及回中偏移。"""
    for g, ticks in PLANS.items():
        seq = [row for row in rows if row['group'] == g]
        angles = [(r['angle_deg'], r['low_deg'], r['high_deg'])
                  if r['status'] in ('paired', 'fixed_right') else None for r in seq]
        for name, i, j in [('out_deg_per_tick', 0, 1), ('back_deg_per_tick', 3, 4),
                           ('hysteresis_deg', 1, 3), ('center_drift_deg', 0, 4)]:
            a, b = angles[i], angles[j]
            value = b[0] - a[0] if a and b else None
            if value is not None and ticks[j] != ticks[i]:
                value /= ticks[j] - ticks[i]
            yield g, name, value
        for i in range(4):
            yield g, 'zero_ticks_%d_%d' % (i, i+1), zero(ticks[i], angles[i], ticks[i+1], angles[i+1])


def save(path, header, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(header)
        for row in rows:
            writer.writerow([round(v, 6) if isinstance(v, float) else v for v in row])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    results, logs = analyze(args.input)
    args.output.mkdir(parents=True, exist_ok=True)
    save(args.output / 'angles.csv', results[0].keys(), (r.values() for r in results))
    save(args.output / 'metrics.csv', ('group', 'metric', 'value'), metrics(results))
    for (side, group, i), (ticks, status, trial) in logs.items():
        print(trial, i, ticks, 'STOP', status)
