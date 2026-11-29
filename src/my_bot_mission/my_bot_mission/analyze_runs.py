"""Summarize capstone runs: success rate, timing, failure reasons."""
import csv
import os
import statistics
import sys
from collections import Counter


def main():
    path = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/capstone_runs/runs.csv')
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print('No runs recorded.')
        return 1

    ok = [r for r in rows if r['success'] == 'True']
    times = [float(r['total_time_s']) for r in ok]
    print(f'Runs:          {len(rows)}')
    print(f'Success rate:  {len(ok)}/{len(rows)} = {100 * len(ok) / len(rows):.0f}%')
    if times:
        print(f'Mission time (successful runs, sim seconds): '
              f'median {statistics.median(times):.1f}, '
              f'mean {statistics.mean(times):.1f}, '
              f'min {min(times):.1f}, max {max(times):.1f}'
              + (f', stdev {statistics.stdev(times):.1f}' if len(times) > 1 else ''))
    attempts = [int(r['to_target_attempts']) + int(r['home_attempts']) for r in rows]
    recoveries = [int(r['to_target_recoveries']) + int(r['home_recoveries']) for r in rows]
    print(f'Avg attempts per run: {statistics.mean(attempts):.2f}   '
          f'Avg Nav2 recoveries per run: {statistics.mean(recoveries):.2f}')
    reasons = Counter(r['failure_reason'] for r in rows if r['success'] != 'True')
    for reason, count in reasons.most_common():
        print(f'  FAIL x{count}: {reason}')
    return 0