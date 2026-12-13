#!/usr/bin/env python3
"""Summarize a kitti_bm log: per-sequence success rate on the hard split and a PASS/FAIL line."""
import argparse
import re

ap = argparse.ArgumentParser()
ap.add_argument('log')
ap.add_argument('--min-succ', type=float, default=0.5)
a = ap.parse_args()

pair_re = re.compile(r'seq: (\d+) hard, (\d+)/(\d+), .*reg_time: ([\d.]+)ms.*, s: (\d), s_v: (\d)')
seqs = {}
with open(a.log, errors='replace') as f:
    for line in f:
        m = pair_re.search(line)
        if m:
            seq = int(m.group(1))
            d = seqs.setdefault(seq, {'n': 0, 'succ': 0, 'upper': 0, 'planned': int(m.group(3))})
            d['n'] += 1
            d['upper'] += int(m.group(5))
            d['succ'] += int(m.group(6))
            d['reg_time'] = float(m.group(4))  # running mean printed by kitti_bm

total = sum(d['n'] for d in seqs.values())
succ = sum(d['succ'] for d in seqs.values())
print('[demo] seq  pairs  success  upper_bound  mean_reg_ms')
for seq, d in sorted(seqs.items()):
    print('[demo] %02d  %4d/%-4d  %.3f  %.3f  %.0f' % (seq, d['n'], d['planned'], d['succ'] / d['n'],
                                                      d['upper'] / d['n'], d['reg_time']))
complete = total > 0 and all(d['n'] == d['planned'] for d in seqs.values())
rate = succ / total if total else 0.0
print('[demo] overall: %d/%d pairs registered within RE<5deg, TE<2m (%.3f)' % (succ, total, rate))
ok = complete and rate >= a.min_succ
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
raise SystemExit(0 if ok else 1)
