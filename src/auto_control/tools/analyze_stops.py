#!/usr/bin/env python3
"""신호등 정지 분석: 웹 [녹화]로 남긴 폴더의 control.csv → 정지마다 감속도·정지선 인식 거리·정차 위치·출발 지연.

  python3 src/auto_control/tools/analyze_stops.py <녹화 폴더> [<녹화 폴더> ...]

정지 1회 = 빨간불 + 정지선으로 정지에 들어간(committed) 구간. 여러 녹화를 한 번에 넣으면 정지에 들어갈 때의
실제 속도로 묶어 요약한다 (설정 속도에 못 미쳐도 됨). 표준 라이브러리만 쓴다.
duty-only(종방향 모드 2) 단계:
  duty 감속  = duty_only_decelerate / _track / _resume (duty를 내려 줄임, 모터는 아직 밀고 있음)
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
RELIABLE_SPEED = 0.12   # 이보다 느리면 센서리스 ERPM이 0으로 툭 떨어지는 등 감속 계산에 쓰지 않음


def num(text):
    try:
        return float(text) if text not in ('', None) else math.nan
    except ValueError:
        return math.nan


def finite(v):
    return isinstance(v, float) and not math.isnan(v) and not math.isinf(v)


def load(path):
    folder = path if os.path.isdir(path) else os.path.dirname(path)
    csv_path = os.path.join(path, 'control.csv') if os.path.isdir(path) else path
    rows = []
    with open(csv_path, newline='') as stream:
        for r in csv.DictReader(stream):
            row = {k: num(v) for k, v in r.items() if k not in ('state', 'phase', 'erpm_source')}
            row.update(state=r['state'], phase=r['phase'], erpm_source=r.get('erpm_source', ''))
            for k in ('brake_mode', 'publish', 'signal', 'red_pending', 'line_tracked', 'committed', 'holding', 'passing'):
                row[k] = int(row[k]) if finite(row[k]) else 0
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
    """[(t, v)] 최소제곱 기울기. 점이 부족하면 nan."""
    if len(points) < 3:
        return math.nan
    ts = [p[0] for p in points]
    vs = [p[1] for p in points]
    tm, vm = statistics.mean(ts), statistics.mean(vs)
    den = sum((t - tm) ** 2 for t in ts)
    if den <= 1e-9:
        return math.nan
    return sum((t - tm) * (v - vm) for t, v in zip(ts, vs)) / den


def windows(rows, length=0.20, max_gap=0.05):
    """rows를 length 초 조각으로 나눔. 사이가 max_gap보다 비면(다른 단계가 끼었으면) 조각을 끊는다."""
    out, cur = [], []
    for r in rows:
        if cur and r['t'] - cur[-1]['t'] > max_gap:
            if len(cur) >= 3 and cur[-1]['t'] - cur[0]['t'] >= length * 0.5:
                out.append(cur)
            cur = []
        if cur and r['t'] - cur[0]['t'] >= length:
            out.append(cur)
            cur = []
        cur.append(r)
    if len(cur) >= 3:
        out.append(cur)
    return out


def peak_decel(rows, window=0.10):
    """믿을 수 있는 속도 구간에서 window 초 차분으로 본 최대 감속 (m/s²)."""
    best, j = 0.0, 0
    for i, r in enumerate(rows):
        while j < i and r['t'] - rows[j]['t'] > window:
            j += 1
        dt = r['t'] - rows[j]['t']
        if dt >= window * 0.8 and r['raw_speed'] >= RELIABLE_SPEED:
            best = max(best, (rows[j]['raw_speed'] - r['raw_speed']) / dt)
    return best


def needed_distance(v, decel, params, margin, coast=None):
    """duty-only 계획(감속 decel → release 속도 → 굴러감)으로 부드럽게 서는 데 필요한 앞범퍼 → 정지선 거리."""
    coast = coast or params.get('duty_only.coast_decel', 0.5)
    rel = params.get('duty_only.coast_release_speed', 0.35)
    delay = params.get('duty_only.response_sec', 0.10)
    at = decel * delay
    duty = ((v + at) ** 2 - at * at - rel * rel) / (2 * decel) if v > rel else 0.0
    return duty + rel * rel / (2 * coast) + margin


def fmt(v, digits=2, unit=''):
    return '-' if not finite(v) else ('%.*f%s' % (digits, v, unit))


def analyze_event(rows, start, params, earliest=0):
    """rows[start]에서 committed가 켜짐. earliest = 직전 정지가 끝난 다음 줄 (그 앞은 보지 않음)."""
    release = params.get('duty_only.coast_release_speed', 0.35)
    fall_rate = params.get('duty_only.duty_fall_rate', 0.06)
    margin = params.get('traffic.stop_margin_m', 0.20)
    planning = params.get('duty_only.planning_decel', 0.45)
    t_commit = rows[start]['t']

    def run_start(key):   # 진입 시점에서 끊기지 않고 이어진 구간의 시작 (직전 정지 뒤, 10초 안)
        k = start
        if not rows[k][key]:
            return None
        while k > earliest and rows[k - 1][key] and t_commit - rows[k - 1]['t'] <= 10.0:
            k -= 1
        return k
    first_red, first_line = run_start('red_pending'), run_start('line_tracked')
    before = [r for r in rows[earliest:start + 1] if t_commit - r['t'] <= 3.0]
    v_max_before = max((r['raw_speed'] for r in before), default=math.nan)

    end = start
    while end + 1 < len(rows) and rows[end + 1]['committed']:
        end += 1
    seg = rows[start:end + 1]
    stop_i = next((k for k, r in enumerate(seg) if abs(r['raw_speed']) < STOP_SPEED and abs(r['speed']) < STOP_SPEED), None)
    approach = seg[:stop_i + 1] if stop_i is not None else seg

    duty_rows = [r for r in approach if r['phase'] in DUTY_PHASES and r['raw_speed'] > release]
    coast_rows = [r for r in approach if r['phase'] in COAST_PHASES and r['raw_speed'] >= RELIABLE_SPEED]
    emergency = [r for r in approach if r['phase'] in EMERGENCY_PHASES]
    # 한계 판정: 0.2초 조각마다 "목표보다 늦은 폭이 계속 커지는" 조각 = 계획이 요구한 감속을 못 따라감
    limited, fall_limited, duty_windows = [], 0, 0
    catchup, catchup_fall = [], 0   # 늦은 폭을 따라잡는 동안 낸 감속 = 최소 능력
    for w in windows(duty_rows):
        lag0, lag1 = w[0]['raw_speed'] - w[0]['target'], w[-1]['raw_speed'] - w[-1]['target']
        achieved = -slope([(r['t'], r['raw_speed']) for r in w])
        duty_rate = -slope([(r['t'], r['duty']) for r in w])
        if not finite(achieved):
            continue
        duty_windows += 1
        if finite(duty_rate) and duty_rate >= 0.9 * fall_rate:
            fall_limited += 1
        if lag1 > 0.10 and lag1 - lag0 > 0.03:
            limited.append(achieved)
        elif lag0 > 0.10 and lag0 - lag1 > 0.03:
            catchup.append(achieved)
            if finite(duty_rate) and duty_rate >= 0.9 * fall_rate:
                catchup_fall += 1
    line_commit = rows[start]['line_m']
    v_commit = rows[start]['raw_speed']
    need = needed_distance(v_commit, planning, params, margin) if finite(v_commit) else math.nan
    final_line = next((r['line_m'] for r in reversed(seg) if finite(r['line_m'])), math.nan)
    min_line = min((r['line_m'] for r in seg if finite(r['line_m'])), default=math.nan)
    reapproach, moving = 0, False
    if stop_i is not None:
        for r in seg[stop_i:]:
            if not moving and r['raw_speed'] > 0.08:
                reapproach, moving = reapproach + 1, True
            elif moving and r['raw_speed'] < STOP_SPEED:
                moving = False
    after = rows[end + 1:end + 1 + 2000]
    green_i = next((k for k, r in enumerate(seg) if k >= (stop_i or 0) and r['signal'] == 2), None)
    t_green = seg[green_i]['t'] if green_i is not None else (rows[end + 1]['t'] if end + 1 < len(rows) else math.nan)
    t_go = next((r['t'] for r in after if r['raw_speed'] > 0.10), math.nan)
    sources = {}
    for r in seg:
        sources[r['erpm_source']] = sources.get(r['erpm_source'], 0) + 1
    return {
        'v_commit': v_commit, 'v_max_before': v_max_before, 'set_speed': params.get('drive.maximum_speed_mps', math.nan),
        'line_first_tracked': rows[first_line]['line_m'] if first_line is not None else math.nan,
        'line_at_commit': line_commit, 'need': need, 'plan_ok': finite(need) and finite(line_commit) and line_commit >= need,
        'red_before_commit_s': t_commit - rows[first_red]['t'] if first_red is not None else math.nan,
        'duty_decel': -slope([(r['t'], r['raw_speed']) for r in duty_rows]),
        'limited_decel': statistics.median(limited) if limited else math.nan, 'limited_windows': len(limited),
        'fall_limited_share': fall_limited / duty_windows if duty_windows else math.nan,
        'catchup_decel': max(catchup) if catchup else math.nan,
        'catchup_fall_share': catchup_fall / len(catchup) if catchup else math.nan,
        'coast_decel': -slope([(r['t'], r['raw_speed']) for r in coast_rows]),
        'peak_decel': peak_decel(approach),
        'max_lag': max((r['raw_speed'] - r['target'] for r in approach), default=math.nan),
        'emergency_s': (emergency[-1]['t'] - emergency[0]['t']) if len(emergency) > 1 else (0.01 if emergency else 0.0),
        'emergency_current': max((r['brake_current'] for r in emergency), default=0.0),
        'stopped': stop_i is not None, 'final_line': final_line, 'min_line': min_line, 'reapproach': reapproach,
        'green_to_go_s': t_go - t_green if finite(t_go) and finite(t_green) else math.nan,
        'erpm_source': max(sources, key=sources.get) if sources else '',
    }


def analyze_file(path):
    rows, params = load(path)
    starts = [i for i in range(1, len(rows)) if rows[i]['committed'] and not rows[i - 1]['committed']]
    if rows and rows[0]['committed']:
        starts.insert(0, 0)
    events, earliest = [], 0
    for s in starts:
        events.append(analyze_event(rows, s, params, earliest))
        end = s
        while end + 1 < len(rows) and rows[end + 1]['committed']:
            end += 1
        earliest = end + 1
    passing = sum(1 for i in range(1, len(rows)) if rows[i]['passing'] and not rows[i - 1]['passing'])
    for e in events:
        e['file'] = os.path.basename(os.path.normpath(path))
    return rows, params, events, passing


def median(events, key):
    values = [e[key] for e in events if finite(e[key])]
    return statistics.median(values) if values else math.nan


def main():
    paths = sys.argv[1:]
    if not paths:
        print(__doc__)
        return 1
    events, params, total_pass = [], {}, 0
    for path in paths:
        rows, p, ev, passing = analyze_file(path)
        params = params or p
        total_pass += passing
        print('%s: control.csv %d줄, %.1f초, 정지 %d회, 설정 최고 속도 %s m/s%s' % (
            os.path.basename(os.path.normpath(path)), len(rows), (rows[-1]['t'] - rows[0]['t']) if rows else 0, len(ev),
            fmt(p.get('drive.maximum_speed_mps', math.nan)), ', 못 서서 통과 %d회' % passing if passing else ''))
        events += ev
    if not events:
        print('정지 구간이 없음 (빨간불과 정지선이 둘 다 인식됐는지, traffic.enabled 확인)')
        return 1
    margin = params.get('traffic.stop_margin_m', 0.20)
    range_max = params.get('traffic.stop_range_max_m', 0.30)
    planning = params.get('duty_only.planning_decel', 0.45)
    events.sort(key=lambda e: e['v_commit'] if finite(e['v_commit']) else 0)

    print('\n정지별 결과 (진입 속도 순. 거리 = 앞범퍼 → 정지선, 양수 = 정지선 앞. 감속 m/s²)')
    header = ('#', '진입속도(직전최고)', '인식', '필요', '계획', 'duty감속', '한계', 'duty하강률제한', '굴러감', '최대',
              '최대지연', '비상', '정차위치', '재접근', '초록→출발')
    print('  ' + ' | '.join(header))
    for k, e in enumerate(events, 1):
        print('  ' + ' | '.join([
            str(k), '%s(%s)' % (fmt(e['v_commit']), fmt(e['v_max_before'])), fmt(e['line_at_commit'], 2, 'm'),
            fmt(e['need'], 2, 'm'), '가능' if e['plan_ok'] else '불가',
            fmt(e['duty_decel']), fmt(e['limited_decel']) if e['limited_windows'] else '-',
            fmt(100 * e['fall_limited_share'], 0, '%'), fmt(e['coast_decel']), fmt(e['peak_decel']),
            fmt(e['max_lag'], 2, 'm/s'),
            ('%.2fs %.1fA' % (e['emergency_s'], e['emergency_current'])) if e['emergency_s'] > 0 else '-',
            fmt(e['final_line'], 2, 'm') + ('' if e['stopped'] else '(못섬)') + ('!' if finite(e['min_line']) and e['min_line'] < 0 else ''),
            str(e['reapproach']), fmt(e['green_to_go_s'], 2, 's')]))
    print('  인식 = 정지선을 잡아 정지에 들어간 거리, 필요 = 지금 계획(감속 %.2f, 굴러감 %.2f)으로 부드럽게 서는 데 필요한 거리' % (
        planning, params.get('duty_only.coast_decel', 0.5)))
    print('  한계 = 목표보다 늦은 폭이 계속 커진 구간의 감속 (계획을 못 따라감). duty하강률제한 = duty가 하강률 상한으로 내려간 비율')
    print('  정차위치 뒤 ! = 정지선을 넘은 적 있음. ERPM 경로: %s' % ', '.join(sorted({e['erpm_source'] for e in events})))

    print('\n진입 속도별 요약 (중앙값)')
    bins = {}
    for e in events:
        if finite(e['v_commit']):
            bins.setdefault(round(e['v_commit'] * 10) / 10, []).append(e)
    for v, group in sorted(bins.items()):
        print('  %.1f m/s (%d회): 인식 %s · 필요 %s · duty %s · 한계 %s · 굴러감 %s · 최대지연 %s · 정차 %s · 비상 %d · 넘음 %d' % (
            v, len(group), fmt(median(group, 'line_at_commit'), 2, 'm'), fmt(median(group, 'need'), 2, 'm'),
            fmt(median(group, 'duty_decel')), fmt(median(group, 'limited_decel')), fmt(median(group, 'coast_decel')),
            fmt(median(group, 'max_lag'), 2, 'm/s'), fmt(median(group, 'final_line'), 2, 'm'),
            sum(1 for e in group if e['emergency_s'] > 0), sum(1 for e in group if finite(e['min_line']) and e['min_line'] < 0)))

    print('\n판단')
    line_seen = median(events, 'line_at_commit')
    coast = median(events, 'coast_decel')
    if finite(line_seen):
        v_ok = max((v / 100 for v in range(30, 300) if needed_distance(v / 100, planning, params, margin) <= line_seen), default=math.nan)
        print('  정지선 인식 거리 %.2f m → 지금 계획으로 부드럽게 서는 진입 속도 상한 약 %s m/s' % (line_seen, fmt(v_ok)))
        if finite(coast):
            v_ok2 = max((v / 100 for v in range(30, 300)
                         if needed_distance(v / 100, planning, params, margin, coast) <= line_seen), default=math.nan)
            print('    (굴러감을 실측 %.2f로 맞추면 약 %s m/s)' % (coast, fmt(v_ok2)))
    if finite(coast):
        print('  duty_only.coast_decel %.2f → 실측 %.2f (%.2f m/s 이상 구간, 회수 %d)' % (
            params.get('duty_only.coast_decel', 0.5), coast, RELIABLE_SPEED, sum(1 for e in events if finite(e['coast_decel']))))
    limited = [e['limited_decel'] for e in events if e['limited_windows'] and finite(e['limited_decel'])]
    if limited:
        share = median([e for e in events if e['limited_windows']], 'fall_limited_share')
        print('  계획을 못 따라간 정지 %d회: 그때 낸 감속 %.2f m/s² (중앙값) → duty-only 감속의 실제 한계' % (len(limited), statistics.median(limited)))
        if finite(share) and share >= 0.5:
            print('    그 구간 %.0f%%에서 duty가 하강률 상한(%.3f/s)으로 내려감 → 제어기 설정이 한계를 정함: duty_only.duty_fall_rate를 올리면 더 줄일 수 있음' % (
                100 * share, params.get('duty_only.duty_fall_rate', 0.06)))
        elif finite(share):
            print('    duty 하강률 상한에는 거의 안 걸림 (%.0f%%) → 차(회생 감속) 자체의 한계' % (100 * share))
    else:
        print('  계획을 못 따라간 구간 없음 → duty-only 감속 한계는 아직 모름 (계획 %.2f는 따라감)' % planning)
    catch = [e for e in events if finite(e['catchup_decel'])]
    if catch:
        best = max(e['catchup_decel'] for e in catch)
        share = median(catch, 'catchup_fall_share')
        print('  목표보다 늦었다가 따라잡는 동안 낸 감속 최대 %.2f m/s² (정지 %d회) → 적어도 이만큼은 duty만으로 가능' % (best, len(catch)))
        if finite(share) and share >= 0.5:
            print('    그때 %.0f%%는 duty가 하강률 상한(%.3f/s)으로 내려가는 중 → 더 세게 줄이려면 duty_only.duty_fall_rate가 먼저 걸림' % (
                100 * share, params.get('duty_only.duty_fall_rate', 0.06)))
    late = [e for e in events if not e['plan_ok']]
    if late:
        bad = [e for e in late if e['emergency_s'] > 0 or (finite(e['min_line']) and e['min_line'] < 0)
               or (finite(e['final_line']) and e['final_line'] > range_max)]
        print('  인식이 필요 거리보다 짧았던 정지 %d회 중 비상 제동·정지선 넘음·허용 범위 밖 정차 %d회' % (len(late), len(bad)))
    final = median(events, 'final_line')
    if finite(final):
        print('  정차 위치 %.2f m (목표 %.2f, 허용 0~%.2f) → 오차 %+.2f m' % (final, margin, range_max, final - margin))
    if total_pass:
        print('  ! 정지선이 너무 가까워 서지 않고 통과한 경우 %d회 (traffic.max_decel_mps2 %.2f 기준 판정)' % (
            total_pass, params.get('traffic.max_decel_mps2', 1.0)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
