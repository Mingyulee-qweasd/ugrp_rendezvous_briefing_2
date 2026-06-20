#!/usr/bin/env python3
"""scripts/summarize_ablation.py — Phase 7 ablation 집계 (heuristic vs vlm).

RESULT_DIR/{mode}/seed{N}/ 구조를 읽어 모드별 지표 비교표를 출력.
각 seed run 디렉터리가 담는 것:
  - exploration_done.txt : elapsed_sec / coverage_pct / task_done / task_failed / task_total (key=value)
  - coverage.csv         : elapsed_sec,coverage_pct (10s 주기)
  - vlm/seq_*/meta.json  : fallback_used / latency_ms / hallucinated_task_ids / n_missing (vlm 모드만)
  - events.txt           : 통신 완료 / 랑데뷰 타임아웃 / [ALLOC] / [TASK_DONE] / [TASK_EXPIRED]

주 지표: mission makespan, task completion rate (exploration_done.txt).
안전 지표: fallback rate, VLM latency, hallucination/missing (vlm meta.json).
TODO: J_pw·긴급 first-response 는 task 개별 발견/완료 시각이 필요 → task_event.csv 계측 보강 후 추가.
"""
import argparse
import csv
import glob
import json
import os
import statistics


def read_done(path):
    """exploration_done.txt(key=value) → dict 또는 None(미완/없음)."""
    if not os.path.exists(path):
        return None
    d = {}
    for line in open(path):
        if '=' in line:
            k, v = line.strip().split('=', 1)
            d[k] = v
    try:
        return {'makespan': float(d['elapsed_sec']),
                'coverage_pct': float(d['coverage_pct']),
                'done': int(d['task_done']),
                'failed': int(d['task_failed']),
                'total': int(d['task_total'])}
    except (KeyError, ValueError):
        return None


def coverage_reach(path, threshold):
    """coverage.csv 에서 처음 threshold% 도달한 elapsed_sec. 미도달이면 None."""
    if not os.path.exists(path):
        return None
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                if float(row['coverage_pct']) >= threshold:
                    return float(row['elapsed_sec'])
            except (KeyError, ValueError):
                continue
    return None


def vlm_stats(run_dir):
    """vlm/seq_*/meta.json 집계. vlm 모드가 아니면(파일 없음) None."""
    metas = sorted(glob.glob(os.path.join(run_dir, 'vlm', 'seq_*', 'meta.json')))
    if not metas:
        return None
    n_calls = len(metas)
    n_fallback = 0
    latencies = []
    n_halluc = 0
    n_missing = 0
    for m in metas:
        try:
            d = json.load(open(m))
        except Exception:
            continue
        if d.get('fallback_used'):
            n_fallback += 1
        lat = d.get('latency_ms')
        if isinstance(lat, (int, float)):
            latencies.append(lat)
        n_halluc += len(d.get('hallucinated_task_ids') or [])
        n_missing += int(d.get('n_missing') or 0)
    return {'n_calls': n_calls, 'n_fallback': n_fallback,
            'fallback_rate': n_fallback / n_calls if n_calls else 0.0,
            'latency_ms': latencies, 'n_halluc': n_halluc, 'n_missing': n_missing}


def event_counts(path):
    """events.txt 에서 랑데부 성공/타임아웃·할당·task 종료 이벤트 카운트."""
    c = {'rv_done': 0, 'rv_timeout': 0, 'alloc': 0,
         'task_done_ev': 0, 'task_expired_ev': 0}
    if not os.path.exists(path):
        return c
    for line in open(path):
        if '통신 완료' in line:
            c['rv_done'] += 1
        if '랑데뷰 타임아웃' in line or '랑데부 타임아웃' in line:
            c['rv_timeout'] += 1
        if '[ALLOC]' in line:
            c['alloc'] += 1
        if '[TASK_DONE]' in line:
            c['task_done_ev'] += 1
        if '[TASK_EXPIRED]' in line:
            c['task_expired_ev'] += 1
    return c


def _mean(xs):
    return statistics.mean(xs) if xs else None


def _fmt(x, nd=1):
    return 'N/A' if x is None else f'{x:.{nd}f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--result_dir', required=True)
    args = ap.parse_args()
    rd = args.result_dir

    modes = sorted(d for d in os.listdir(rd)
                   if os.path.isdir(os.path.join(rd, d)))
    summary = {}
    per_run = []
    for mode in modes:
        seeds = sorted(glob.glob(os.path.join(rd, mode, 'seed*')))
        agg = {'makespan': [], 'completion': [], 'failed': [], 't98': [],
               'fallback_rate': [], 'latency': [], 'halluc': 0, 'missing': 0,
               'rv_done': 0, 'rv_timeout': 0, 'n_runs': 0, 'n_incomplete': 0}
        for sdir in seeds:
            seed = os.path.basename(sdir).replace('seed', '')
            done = read_done(os.path.join(sdir, 'exploration_done.txt'))
            t98 = coverage_reach(os.path.join(sdir, 'coverage.csv'), 98.0)
            vs = vlm_stats(sdir)
            ev = event_counts(os.path.join(sdir, 'events.txt'))
            agg['n_runs'] += 1
            comp = None
            if done:
                agg['makespan'].append(done['makespan'])
                comp = done['done'] / done['total'] if done['total'] else 0.0
                agg['completion'].append(comp)
                agg['failed'].append(done['failed'])
            else:
                agg['n_incomplete'] += 1
            if t98 is not None:
                agg['t98'].append(t98)
            if vs:
                agg['fallback_rate'].append(vs['fallback_rate'])
                agg['latency'].extend(vs['latency_ms'])
                agg['halluc'] += vs['n_halluc']
                agg['missing'] += vs['n_missing']
            agg['rv_done'] += ev['rv_done']
            agg['rv_timeout'] += ev['rv_timeout']
            lat_med = (statistics.median(vs['latency_ms'])
                       if vs and vs['latency_ms'] else None)
            per_run.append([
                mode, seed,
                '' if not done else f"{done['makespan']:.1f}",
                '' if comp is None else f"{done['done']}/{done['total']}",
                '' if t98 is None else f'{t98:.1f}',
                '' if not vs else f"{vs['fallback_rate']:.2f}",
                '' if lat_med is None else f'{lat_med:.0f}',
                '' if not vs else vs['n_halluc']])
        summary[mode] = agg

    out_csv = os.path.join(rd, 'ablation_runs.csv')
    with open(out_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['mode', 'seed', 'makespan_s', 'completion', 't98_s',
                    'fallback_rate', 'latency_med_ms', 'halluc'])
        w.writerows(per_run)

    print('=== Phase 7 Ablation 요약 ===')
    print(f'result_dir: {rd}\n')
    hdr = (f'{"mode":<10}{"runs":>5}{"makespan":>10}{"compl%":>8}'
           f'{"t98":>7}{"fb_rate":>8}{"lat_med":>8}{"halluc":>7}{"miss":>5}{"rv d/t":>8}')
    print(hdr)
    print('-' * len(hdr))
    for mode in modes:
        a = summary[mode]
        comp = _mean(a['completion'])
        lat = statistics.median(a['latency']) if a['latency'] else None
        fb = _mean(a['fallback_rate'])
        comp_s = 'N/A' if comp is None else f'{comp * 100:.0f}'
        fb_s = 'N/A' if fb is None else f'{fb:.2f}'
        lat_s = 'N/A' if lat is None else f'{lat:.0f}'
        rv_s = f'{a["rv_done"]}/{a["rv_timeout"]}'
        print(f'{mode:<10}{a["n_runs"]:>5}{_fmt(_mean(a["makespan"])):>10}'
              f'{comp_s:>8}{_fmt(_mean(a["t98"])):>7}{fb_s:>8}'
              f'{lat_s:>8}{a["halluc"]:>7}{a["missing"]:>5}{rv_s:>8}')
        if a['n_incomplete']:
            print(f'{"":<10}(미완 {a["n_incomplete"]}/{a["n_runs"]} run — makespan censored)')
    print(f'\nper-run: {out_csv}')
    print('주의: J_pw·긴급 first-response 는 task 개별 시각(task_event.csv) 보강 후 추가.')


if __name__ == '__main__':
    main()
