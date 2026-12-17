#!/usr/bin/env python3
"""compare.py <cpp frames.txt> <swift frames.txt> (scripts/oss_check/system/exact, 5 Dec 2026): the first frame whose
line differs (state, keyframes, map points, drawer values, Tcw bits), the keyframe counts C++/Swift at 16 checkpoints,
lost frames. Prints "IDENTICAL" when every line is equal."""
import sys
a=[l.split() for l in open(sys.argv[1]) if not l.startswith('L ')]
b=[l.split() for l in open(sys.argv[2]) if not l.startswith('L ')]
n=min(len(a),len(b)); first=None
for i in range(n):
    if a[i]!=b[i]: first=i; break
print('frames', len(a), len(b), 'first diff', first)
if first is not None:
    for i in range(first, min(first+3,n)): print(' C', ' '.join(a[i][:8]), '\n S', ' '.join(b[i][:8]))
print('nKF:', ' '.join(f'{a[i][0]}:{a[i][2]}/{b[i][2]}' for i in range(0,n,max(1,n//15))), f'end:{a[n-1][2]}/{b[n-1][2]}')
print('lost C', sum(1 for x in a if x[1]!='2'), 'S', sum(1 for x in b if x[1]!='2'))
print('IDENTICAL' if first is None and len(a) == len(b) else 'DIFFERENT')
