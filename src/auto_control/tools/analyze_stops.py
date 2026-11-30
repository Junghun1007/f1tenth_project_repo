#!/usr/bin/env python3
"""신호등 정지 분석: 웹 [녹화]로 남긴 폴더의 control.csv → 정지마다 감속도·정지선 인식 거리·정차 위치·출발 지연.

  python3 src/auto_control/tools/analyze_stops.py <녹화 폴더 또는 control.csv>

정지 1회 = 빨간불 + 정지선으로 정지에 들어간(committed) 구간. 표준 라이브러리만 쓴다.
duty-only(종방향 모드 2) 기준으로 단계를 나눈다:
  duty 감속  = duty_only_decelerate / _track / _resume (duty를 내려 회생 감속)
  굴러감     = duty_only_coast (모터를 풀고 굴러서 정지)
  비상 제동  = duty_only_emergency_brake (제동 전류)
"""
import csv
import math
import os
import re
import statistics
import sys

DUTY_PHASES = {'duty_only_decelerate', 'duty_only_track', 'duty_only_resume', 'duty_only_start'}
COAST_PHASES = {'duty_only_coast'}
EMERGENCY_PHASES = {'duty_only_emergency_brake'}
STOP_SPEED = 0.05


def num(text):
    try:
        return float(text) if text not in ('', None) else math.nan
    except ValueError:
        return math.nan


def load(path):
    folder = path if os.path.isdir(path) else os.path.dirname(path)
    csv_path = os.path.join(path, 'control.csv') if os.path.isdir(path) else path
    rows = []
    with open(csv_path, newline='') as stream:
        for r in csv.DictReader(stream):
            row = {k: num(v) for k, v in r.items() if k not in ('state', 'phase', 'erpm_source')}
            row.update(state=r['state'], phase=r['phase'], erpm_source=r.get('erpm_source', ''))
            for k in ('brake_mode', 'publish', 'signal', 'red_pending', 'line_tracked', 'committed', 'holding', 'passing'):
                row[k] = int(row[k]) if not math.isnan(row[k]) else 0
            rows.append(row)
    params = {}
    yaml_path = os.path.join(folder, 'params.yaml')
    if os.path.isfile(yaml_path):
        for line in open(yaml_path):
            m = re.match(r'\s*([\w.]+):\s*([-\d.eE+]+)\s*(#.*)?$', line)
            if m:
                params[m.group(1)] = float(m.group(2))
    return rows, params


def slope(points):
    """[(t, v)] 최소제곱 기울기 (m/s²). 점이 부족하면 nan."""
    if len(points) < 3:
        return math.nan
    ts = [p[0] for p in points]
    vs = [p[1] for p in points]
    tm, vm = statistics.mean(ts), statistics.mean(vs)
    den = sum((t - tm) ** 2 for t in ts)
    if den <= 1e-9:
        return math.nan
    return sum((t - tm) * (v - vm) for t, v in zip(ts, vs)) / den


def peak_decel(rows, window=0.10):
    """원속도의 window 초 차분으로 본 최대 감속 (m/s²)."""
    best, j = 0.0, 0
    for i, r in enumerate(rows):
        while j < i and r['t'] - rows[j]['t'] > window:
            j += 1
        dt = r['t'] - rows[j]['t']
        if dt >= window * 0.8:
            best = max(best, (rows[j]['raw_speed'] - r['raw_speed']) / dt)
    return best


def fmt(v, digits=2, unit=''):
    return '-' if v is None or (isinstance(v, float) and math.isnan(v)) else ('%.*f%s' % (digits, v, unit))


def analyze_event(rows, start, params, earliest=0):
    """rows[start]에서 committed가 켜짐. earliest = 직전 정지가 끝난 다음 줄 (그 앞은 보지 않음). 정지 1회 결과 dict."""
    release_speed = params.get('duty_only.coast_release_speed', 0.35)
    t_commit = rows[start]['t']
    # 뒤로: 진입 시점에서 끊기지 않고 이어진 구간의 시작 (빨간불 기억, 정지선 추적). 직전 정지 뒤·10초 안만
    def run_start(key):
        k = start
        if not rows[k][key]:
            return None
        while k > earliest and rows[k - 1][key] and t_commit - rows[k - 1]['t'] <= 10.0:
            k -= 1
        return k
    first_red = run_start('red_pending')
    first_line = run_start('line_tracked')
    # 정지선 원관측: 추적 시작 0.5초 전부터 진입까지 처음 잡힌 값과 가장 먼 값
    first_raw, raw_max = None, math.nan
    if first_line is not None:
        k = first_line
        while k > earliest and rows[first_line]['t'] - rows[k - 1]['t'] <= 0.5:
            k -= 1
        for i in range(k, start + 1):
            value = rows[i]['stop_line_raw_m']
            if not math.isnan(value):
                first_raw = i if first_raw is None else first_raw
                raw_max = value if math.isnan(raw_max) else max(raw_max, value)
    # 앞으로: 정지 유지 → 초록불 → 해제
    end = start
    while end + 1 < len(rows) and rows[end + 1]['committed']:
        end += 1
    seg = rows[start:end + 1]
    stop_i = next((k for k, r in enumerate(seg) if abs(r['raw_speed']) < STOP_SPEED and abs(r['speed']) < STOP_SPEED), None)
    approach = seg[:stop_i + 1] if stop_i is not None else seg
    duty_pts = [(r['t'], r['raw_speed']) for r in approach if r['phase'] in DUTY_PHASES and r['raw_speed'] > release_speed]
    coast_pts = [(r['t'], r['raw_speed']) for r in approach if r['phase'] in COAST_PHASES and r['raw_speed'] > STOP_SPEED]
    emergency = [r for r in approach if r['phase'] in EMERGENCY_PHASES]
    # 목표보다 0.1 m/s 넘게 빠른 동안 = 낼 수 있는 만큼 줄이는 중 → 그때 감속도가 능력의 하한
    lag_pts = [(r['t'], r['raw_speed']) for r in approach
               if r['phase'] in DUTY_PHASES and r['raw_speed'] - r['target'] > 0.10 and r['raw_speed'] > release_speed]
    line_at_stop = seg[stop_i]['line_m'] if stop_i is not None else math.nan
    min_line = min((r['line_m'] for r in seg if not math.isnan(r['line_m'])), default=math.nan)
    # 짧게 서서 다시 다가간 횟수 (정지 후 0.08 m/s 넘게 다시 움직임)
    reapproach = 0
    if stop_i is not None:
        moving = False
        for r in seg[stop_i:]:
            if not moving and r['raw_speed'] > 0.08:
                reapproach, moving = reapproach + 1, True
            elif moving and r['raw_speed'] < STOP_SPEED:
                moving = False
    final_line = next((r['line_m'] for r in reversed(seg) if not math.isnan(r['line_m'])), math.nan)
    # 초록불 → 출발
    after = rows[end + 1:end + 1 + 2000]
    green_i = next((k for k, r in enumerate(seg) if k >= (stop_i or 0) and r['signal'] == 2), None)
    t_green = seg[green_i]['t'] if green_i is not None else (rows[end + 1]['t'] if end + 1 < len(rows) else math.nan)
    t_go = next((r['t'] for r in after if r['raw_speed'] > 0.10), math.nan)
    holding = any(r['holding'] for r in seg)
    sources = {}
    for r in seg:
        sources[r['erpm_source']] = sources.get(r['erpm_source'], 0) + 1
    return {
        't_commit': t_commit,
        'v_commit': rows[start]['raw_speed'],
        'line_at_commit': rows[start]['line_m'],
        'line_first_tracked': rows[first_line]['line_m'] if first_line is not None else math.nan,
        'raw_first_axle': rows[first_raw]['stop_line_raw_m'] if first_raw is not None else math.nan,
        'raw_max_axle': raw_max,
        'red_before_commit_s': t_commit - rows[first_red]['t'] if first_red is not None else math.nan,
        'duty_decel': -slope(duty_pts),
        'duty_capability': -slope(lag_pts),
        'coast_decel': -slope(coast_pts),
        'coast_s': (coast_pts[-1][0] - coast_pts[0][0]) if len(coast_pts) > 1 else 0.0,
        'peak_decel': peak_decel(approach),
        'emergency_s': (emergency[-1]['t'] - emergency[0]['t']) if len(emergency) > 1 else 0.0,
        'emergency_current': max((r['brake_current'] for r in emergency), default=0.0),
        'max_overspeed': max((r['raw_speed'] - r['target'] for r in approach), default=math.nan),
        'stopped': stop_i is not None,
        'line_at_stop': line_at_stop,
        'final_line': final_line,
        'min_line': min_line,
        'holding': holding,
        'reapproach': reapproach,
        'green_to_go_s': t_go - t_green if not (math.isnan(t_go) or math.isnan(t_green)) else math.nan,
        'erpm_source': max(sources, key=sources.get) if sources else '',
    }


def needed_distance(v, decel, params, margin):
    """duty-only 계획(감속 decel → release 속도 → 굴러감)으로 부드럽게 서는 데 필요한 앞범퍼 → 정지선 거리."""
    coast = params.get('duty_only.coast_decel', 0.5)
    rel = params.get('duty_only.coast_release_speed', 0.35)
    delay = params.get('duty_only.response_sec', 0.10)
    at = decel * delay
    duty = ((v + at) ** 2 - at * at - rel * rel) / (2 * decel) if v > rel else 0.0
    return duty + rel * rel / (2 * coast) + margin


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    rows, params = load(sys.argv[1])
    if not rows:
        print('control.csv가 비어 있음')
        return 1
    starts = [i for i in range(1, len(rows)) if rows[i]['committed'] and not rows[i - 1]['committed']]
    if rows[0]['committed']:
        starts.insert(0, 0)
    duration = rows[-1]['t'] - rows[0]['t']
    print('control.csv %d줄, %.1f초, 정지 진입 %d회' % (len(rows), duration, len(starts)))
    passing = sum(1 for i in range(1, len(rows)) if rows[i]['passing'] and not rows[i - 1]['passing'])
    if passing:
        print('  ! 정지선이 너무 가까워 통과한 경우 %d회 (빨간불 + 정지선을 봤지만 설 수 없다고 판단)' % passing)
    if not starts:
        print('정지 구간이 없음 (빨간불과 정지선이 둘 다 인식됐는지, traffic.enabled 확인)')
        return 1
    margin = params.get('traffic.stop_margin_m', 0.20)
    range_max = params.get('traffic.stop_range_max_m', 0.30)
    events, earliest = [], 0
    for s in starts:
        events.append(analyze_event(rows, s, params, earliest))
        end = s
        while end + 1 < len(rows) and rows[end + 1]['committed']:
            end += 1
        earliest = end + 1

    print('\n정지별 결과 (거리는 앞범퍼 → 정지선, 양수 = 정지선 앞)')
    header = ('#', '진입속도', '처음 인식', '진입 거리', 'duty감속', '능력하한', '굴러감', '최대감속', '비상', '정차 위치', '재접근', '초록→출발')
    print('  ' + ' | '.join(header))
    for k, e in enumerate(events, 1):
        print('  ' + ' | '.join([
            str(k), fmt(e['v_commit'], 2, 'm/s'), fmt(e['line_first_tracked'], 2, 'm'), fmt(e['line_at_commit'], 2, 'm'),
            fmt(e['duty_decel'], 2), fmt(e['duty_capability'], 2), fmt(e['coast_decel'], 2), fmt(e['peak_decel'], 2),
            ('%.2fs %.1fA' % (e['emergency_s'], e['emergency_current'])) if e['emergency_s'] > 0 else '-',
            fmt(e['final_line'], 2, 'm') + ('' if e['stopped'] else ' (못 섬)'),
            str(e['reapproach']), fmt(e['green_to_go_s'], 2, 's')]))
    print('  (감속도 단위 m/s². 처음 인식 = 정지선 추적을 시작한 거리. ERPM 경로: %s)' % ', '.join(sorted({e['erpm_source'] for e in events})))

    def med(key):
        values = [e[key] for e in events if isinstance(e[key], float) and not math.isnan(e[key])]
        return statistics.median(values) if values else math.nan

    print('\n요약 (중앙값)')
    print('  정지선 처음 인식 %s · 정지 진입 시 %s · 진입 속도 %s' % (
        fmt(med('line_first_tracked'), 2, ' m'), fmt(med('line_at_commit'), 2, ' m'), fmt(med('v_commit'), 2, ' m/s')))
    print('  duty 감속 %s · 목표보다 늦을 때(능력 하한) %s · 굴러감 %s · 최대 %s (m/s²)' % (
        fmt(med('duty_decel')), fmt(med('duty_capability')), fmt(med('coast_decel')), fmt(med('peak_decel'))))
    print('  정차 위치 %s (목표 %.2f m, 허용 0~%.2f m) · 정지선 넘은 정지 %d회 · 비상 제동 %d회' % (
        fmt(med('final_line'), 2, ' m'), margin, range_max,
        sum(1 for e in events if not math.isnan(e['min_line']) and e['min_line'] < 0),
        sum(1 for e in events if e['emergency_s'] > 0)))

    print('\n설정 판단 (지금 값 → 측정 근거)')
    coast = med('coast_decel')
    if not math.isnan(coast):
        print('  duty_only.coast_decel        %.2f → %.2f  (굴러가는 구간 실측 중앙값)' % (params.get('duty_only.coast_decel', 0.5), coast))
    capability = max((e['duty_capability'] for e in events if not math.isnan(e['duty_capability'])), default=math.nan)
    peak = med('peak_decel')
    planning = params.get('duty_only.planning_decel', 0.45)
    if not math.isnan(capability):
        print('  duty 감속 능력 하한           %.2f m/s² (목표보다 늦은 동안 낸 감속의 최댓값)' % capability)
        print('  duty_only.planning_decel     %.2f → 능력의 60%% ≈ %.2f 이하 권장' % (planning, 0.6 * capability))
        print('  traffic.max_decel_mps2       %.2f → 능력 하한 %.2f 이하여야 "설 수 있다" 판정이 맞음' % (
            params.get('traffic.max_decel_mps2', 1.0), capability))
    elif not math.isnan(peak):
        print('  목표를 늦게 따라간 구간이 없어 능력은 모름 (계획 %.2f를 문제없이 따라감, 최대 %.2f까지 냄)' % (planning, peak))
    final = med('final_line')
    if not math.isnan(final):
        error = final - margin
        print('  정차 위치 오차 %+.2f m (%s)' % (error, '목표보다 정지선에서 멀리 섬: 굴러감이 실제로 더 셈' if error > 0
                                              else '목표보다 정지선 쪽으로 더 감: 굴러감이 실제로 약함'))
    v = med('v_commit')
    first = med('line_first_tracked')
    if not math.isnan(v) and not math.isnan(first):
        for decel in sorted({planning, params.get('traffic.decel_mps2', 0.8)}):
            need = needed_distance(v, decel, params, margin)
            print('  %.2f m/s에서 감속 %.2f로 부드럽게 서려면 %.2f m 필요 → 실제 인식 %.2f m: %s' % (
                v, decel, need, first, '충분' if first >= need else '부족 (그 사이는 계획보다 세게 감속)'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
