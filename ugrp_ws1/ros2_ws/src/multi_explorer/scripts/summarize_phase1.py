#!/usr/bin/env python3
"""scripts/summarize_phase1.py — Phase 1 결과 후처리 + Gate 판정.

계획서 crystalline-stargazing-gizmo.md §C-4.
abort.log 존재 시 모든 행 FAIL + exit 2.
"""
import argparse
import csv
import glob
import os
import re
import statistics
import sys

GOAL_ASSIGN_RE = re.compile(
    r'\[GOAL_ASSIGN\]\s+robot=(\S+)\s+reason=(\S+)\s+'
    r'target=\(([-+\d.]+),([-+\d.]+)\)\s+t=([-+\d.]+)')
SEED_RE = re.compile(r'seed(\d+)')


def parse_coverage_csv(path):
    # 첫 ≥95% 행의 elapsed_sec. 미도달이면 None.
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                if float(row['coverage_pct']) >= 95.0:
                    return float(row['elapsed_sec'])
            except (KeyError, ValueError):
                continue
    return None


def count_rendezvous(events_path):
    done = timeout = 0
    with open(events_path) as f:
        for line in f:
            if '통신 완료' in line:
                done += 1
            if '랑데뷰 타임아웃' in line:
                timeout += 1
    return done, timeout


def count_concurrent_frontier(events_path, dt_max=5.0, d_max=0.5):
    # reason=frontier 라인만 페어링. (다른 robot) ∧ (시간차≤dt_max) ∧ (좌표차≤d_max).
    assigns = []
    with open(events_path) as f:
        for line in f:
            m = GOAL_ASSIGN_RE.search(line)
            if not m or m.group(2) != 'frontier':
                continue
            assigns.append((m.group(1), float(m.group(3)),
                            float(m.group(4)), float(m.group(5))))
    count = 0
    for i in range(len(assigns)):
        ri, xi, yi, ti = assigns[i]
        for j in range(i + 1, len(assigns)):
            rj, xj, yj, tj = assigns[j]
            if ri == rj:
                continue
            if abs(tj - ti) > dt_max:
                continue
            if ((xj - xi) ** 2 + (yj - yi) ** 2) ** 0.5 > d_max:
                continue
            count += 1
    return count


def count_merge_warnings(events_path):
    cnt = 0
    with open(events_path) as f:
        for line in f:
            if '[GT_MERGE] yaw drift' in line or 'sub-cell residual' in line:
                cnt += 1
    return cnt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--result_dir', required=True)
    args = ap.parse_args()
    rd = args.result_dir

    abort = os.path.exists(os.path.join(rd, 'abort.log'))
    cov_csvs = sorted(glob.glob(os.path.join(rd, 'coverage_seed*.csv')))

    rows = []  # (seed, t95, done, timeout, concurrent, merge_warn)
    for cov in cov_csvs:
        m = SEED_RE.search(os.path.basename(cov))
        if not m:
            continue
        seed = int(m.group(1))
        t95 = parse_coverage_csv(cov)
        ev = os.path.join(rd, f'events_seed{seed}.txt')
        if os.path.exists(ev):
            done, timeout = count_rendezvous(ev)
            concurrent = count_concurrent_frontier(ev)
            merge_warn = count_merge_warnings(ev)
        else:
            done = timeout = concurrent = merge_warn = 0
        rows.append((seed, t95, done, timeout, concurrent, merge_warn))

    sum_path = os.path.join(rd, 'summary.csv')
    with open(sum_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seed', 't95_sec', 'rendezvous_done', 'rendezvous_timeout',
                    'concurrent_frontier', 'merge_warnings'])
        for seed, t95, done, timeout, conc, mw in rows:
            w.writerow([seed, '' if t95 is None else f'{t95:.1f}',
                        done, timeout, conc, mw])
        if abort:
            f.write('# ABORTED — abort.log 존재. 일부 seed 미완.\n')

    arrived = [r for r in rows if r[1] is not None]
    mean_t95 = statistics.mean([r[1] for r in arrived]) if arrived else None
    total_done = sum(r[2] for r in rows)
    total_timeout = sum(r[3] for r in rows)
    total_conc = sum(r[4] for r in rows)
    total_mw = sum(r[5] for r in rows)
    have_5 = (len(rows) >= 5) and not abort
    rate = (total_done / (total_done + total_timeout) * 100.0
            if (total_done + total_timeout) > 0 else 0.0)

    cov_ok = (not abort) and len(arrived) >= 5 and mean_t95 is not None \
        and mean_t95 <= 300.0
    conc_ok = (not abort) and total_conc == 0
    merge_ok = (not abort) and total_mw == 0

    def fmt(passed, reason):
        if abort:
            return f'FAIL (incomplete: abort) — {reason}'
        return ('PASS' if passed else 'FAIL') + ' — ' + reason

    gate_path = os.path.join(rd, 'gate_report.txt')
    mean_str = 'N/A' if mean_t95 is None else f'{mean_t95:.1f}s'
    cov_reason = f'mean={mean_str}, 도달={len(arrived)}/{len(rows)} seed'
    conc_reason = f'total={total_conc}'
    merge_reason = f'warnings={total_mw}'
    have5_reason = f'수집={len(rows)}/5'
    with open(gate_path, 'w') as f:
        f.write('=== Phase 1 Gate Report ===\n')
        f.write(f'1. coverage 95%: {fmt(cov_ok, cov_reason)}\n')
        f.write(f'2. 동시 할당: {fmt(conc_ok, conc_reason)}\n')
        f.write(f'3. 정밀 merge: {fmt(merge_ok, merge_reason)}\n')
        if abort:
            f.write(f'4. rendezvous: FAIL (incomplete: abort) — '
                    f'완료={total_done} 타임아웃={total_timeout}\n')
        else:
            f.write(f'4. rendezvous: REPORT — 완료={total_done} '
                    f'타임아웃={total_timeout} 성공률={rate:.1f}%\n')
        f.write(f'5. 5 seed 데이터: {fmt(have_5, have5_reason)}\n')
        if abort:
            f.write('\n[디버그] abort.log 의 복구 절차 참조. '
                    'docker compose restart 후 미완 seed 재실행.\n')
        elif not (cov_ok and conc_ok and merge_ok):
            f.write('\n[디버그 힌트]\n')
            if not cov_ok:
                f.write('  - coverage 미달: snapshot PNG 확인, '
                        '"navigate timeout" 로그 grep, K-means sizes 분포 확인\n')
            if not conc_ok:
                f.write('  - 동시 할당: [GOAL_ASSIGN] 페어 시각·좌표 출력, '
                        'K-means 분배 결과 같은 frontier 가 두 zone 에 포함됐는지 확인\n')
            if not merge_ok:
                f.write('  - 정밀 merge 경고: oracle_pose/slam yaw drift 확인, '
                        'SE(2) 보정 필요 환경 검토\n')

    with open(gate_path) as f:
        print(f.read())
    print(f'summary.csv: {sum_path}')

    if abort:
        sys.exit(2)
    sys.exit(0 if (cov_ok and conc_ok and merge_ok and have_5) else 1)


if __name__ == '__main__':
    main()
