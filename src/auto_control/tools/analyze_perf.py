#!/usr/bin/env python3
"""퍼포먼스 로그 분석: 웹 [녹화]에서 '퍼포먼스 로그'를 켜고 남긴 폴더의 perf.csv·usage.csv → 단계별 연산 시간 분포.

  python3 src/auto_control/tools/analyze_perf.py <녹화 폴더> [--all] [--csv 출력.csv]

기본은 control.csv에서 상태가 DRIVING인 구간만 본다 (--all: 녹화 전체).
단계별로 횟수·초당 횟수·ms의 p50/p90/p99/max, 그리고 연속한 두 기록 사이 간격(gap)의 p50/p99를 낸다.
  - lane_latency  : 촬영 → 주행 노드 도착 (카메라·BEV·차선 추론 포함 전체 인지 지연)
  - lane_pre / lane_infer / lane_geom : line_detactor 안의 전처리·추론·기하 (결과 메시지에 실린 값)
  - memory_plan   : 차선 결과 하나를 받아 계획까지 (주행 노드 안)
  - plan          : 회피 경로 탐색(Frenet DP·롤아웃)
  - control       : 제어 한 번. gap = 실제 명령 주기 (차선 결과가 늦으면 길어짐)
  - yolo_* / depth_wait : 검출기. yolo_boxes는 ms 칸에 박스 개수(개)
  - cam_rgb / cam_depth / imu : 측정 → 도착 지연, 초당 횟수 = 도착 FPS
표준 라이브러리만 쓴다.
"""
import argparse
import csv
import math
import os
import statistics
import sys


def pct(sorted_values, q):
    if not sorted_values:
        return math.nan
    i = min(len(sorted_values) - 1, max(0, int(math.ceil(q * len(sorted_values))) - 1))
    return sorted_values[i]


def driving_windows(folder):
    """control.csv에서 DRIVING이 이어진 [시작, 끝] 구간들. 파일이 없으면 None (= 전체)."""
    path = os.path.join(folder, 'control.csv')
    if not os.path.exists(path):
        return None
    windows, start, last = [], None, None
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            try:
                t = float(row['t'])
            except (KeyError, ValueError):
                continue
            if row.get('state') == 'DRIVING':
                if start is None:
                    start = t
                last = t
            elif start is not None:
                windows.append((start, last))
                start = None
    if start is not None:
        windows.append((start, last))
    return windows


def inside(t, windows):
    return windows is None or any(a <= t <= b for a, b in windows)


def load_perf(folder, windows):
    stages = {}
    order = []
    with open(os.path.join(folder, 'perf.csv'), newline='') as f:
        for row in csv.DictReader(f):
            try:
                t, ms = float(row['t_end']), float(row['ms'])
            except (KeyError, ValueError):
                continue
            if not inside(t, windows):
                continue
            name = row['stage']
            if name not in stages:
                stages[name] = []
                order.append(name)
            stages[name].append((t, ms))
    return order, stages


def summarize(order, stages, duration):
    rows = []
    for name in order:
        samples = stages[name]
        ms = sorted(v for _, v in samples)
        times = [t for t, _ in samples]
        # 구간이 여러 개면 구간 사이 간격이 섞이므로 1초 넘는 간격은 뺀다
        gaps = sorted((b - a) * 1000.0 for a, b in zip(times, times[1:]) if 0 <= b - a <= 1.0)
        rows.append({
            'stage': name, 'count': len(ms), 'hz': len(ms) / duration if duration > 0 else math.nan,
            'mean': statistics.fmean(ms), 'p50': pct(ms, 0.5), 'p90': pct(ms, 0.9), 'p99': pct(ms, 0.99), 'max': ms[-1],
            'gap_p50': pct(gaps, 0.5), 'gap_p99': pct(gaps, 0.99),
        })
    return rows


def usage_summary(folder, windows):
    path = os.path.join(folder, 'usage.csv')
    if not os.path.exists(path):
        return {}
    cols = {'cpu_percent': [], 'process_cpu_percent': [], 'mem_percent': [], 'gpu_percent': []}
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            try:
                t = float(row['t'])
            except (KeyError, ValueError):
                continue
            if not inside(t, windows):
                continue
            for k in cols:
                try:
                    cols[k].append(float(row[k]))
                except (KeyError, ValueError):
                    pass
    return {k: (statistics.fmean(v), max(v)) for k, v in cols.items() if v}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--all', action='store_true', help='DRIVING 구간만이 아니라 녹화 전체')
    ap.add_argument('--csv', help='요약을 CSV로도 저장')
    args = ap.parse_args(argv)

    if not os.path.exists(os.path.join(args.folder, 'perf.csv')):
        print(f'{args.folder}: perf.csv 없음 (녹화할 때 퍼포먼스 로그를 켜야 함)', file=sys.stderr)
        return 1
    windows = None if args.all else driving_windows(args.folder)
    if windows is not None and not windows:
        print('DRIVING 구간이 없어 녹화 전체를 봅니다 (--all과 같음)')
        windows = None
    order, stages = load_perf(args.folder, windows)
    if not order:
        print('기록된 단계가 없음', file=sys.stderr)
        return 1
    if windows is None:
        ts = [t for s in stages.values() for t, _ in s]
        duration = max(ts) - min(ts)
        scope = '녹화 전체'
    else:
        duration = sum(b - a for a, b in windows)
        scope = f'DRIVING {len(windows)}구간'
    rows = summarize(order, stages, duration)

    print(f'{args.folder}  ({scope}, {duration:.1f} s)')
    head = f'{"stage":<18}{"count":>7}{"Hz":>7}{"mean":>8}{"p50":>8}{"p90":>8}{"p99":>8}{"max":>8}{"gap50":>8}{"gap99":>8}'
    print(head + '\n' + '-' * len(head))
    for r in rows:
        print(f'{r["stage"]:<18}{r["count"]:>7}{r["hz"]:>7.1f}{r["mean"]:>8.2f}{r["p50"]:>8.2f}{r["p90"]:>8.2f}'
              f'{r["p99"]:>8.2f}{r["max"]:>8.2f}{r["gap_p50"]:>8.1f}{r["gap_p99"]:>8.1f}')
    print('(ms 단위. gap = 같은 단계 연속 기록 사이 간격 ms. yolo_boxes는 ms 대신 박스 개수)')

    usage = usage_summary(args.folder, windows)
    if usage:
        print('\n사용률 (평균 / 최대 %): ' + ', '.join(f'{k.replace("_percent", "")} {m:.0f} / {x:.0f}' for k, (m, x) in usage.items()))

    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f'\n저장: {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
