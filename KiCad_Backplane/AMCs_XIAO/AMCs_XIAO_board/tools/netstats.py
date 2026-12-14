"""netstats.py board.kicad_pcb [board2] -- per-net track length by layer, via count, min width."""
import sys, math, collections
sys.path.insert(0, 'tools'); import sexp
def f(n, k): return [c for c in n if isinstance(c, list) and c and c[0] == k]
def f1(n, k):
    r = f(n, k); return r[0] if r else None
def stats(p):
    t = sexp.parse(open(p, encoding='utf-8').read())[0]
    S = collections.defaultdict(lambda: {'L': collections.Counter(), 'v': 0, 'w': 9})
    for s in f(t, 'segment'):
        a, b = f1(s, 'start'), f1(s, 'end'); n = str(f1(s, 'net')[1])
        S[n]['L'][str(f1(s, 'layer')[1])] += math.hypot(float(a[1]) - float(b[1]), float(a[2]) - float(b[2]))
        S[n]['w'] = min(S[n]['w'], float(f1(s, 'width')[1]))
    for v in f(t, 'via'):
        S[str(f1(v, 'net')[1])]['v'] += 1
    return S
A = stats(sys.argv[1]); B = stats(sys.argv[2]) if len(sys.argv) > 2 else None
def fmt(s): return 'F%5.1f B%5.1f I2%5.1f v%2d w%.2f' % (s['L']['F.Cu'], s['L']['B.Cu'], s['L']['In2.Cu'], s['v'], s['w'] if s['w'] < 9 else 0)
for n in sorted(set(A) | set(B or {})):
    if n.startswith('Net-(U') and 'DCDC' in n or 'HGND' in n or 'HLDO' in n: continue
    print('%-32s %s %s' % (n[-32:], fmt(A[n]), ('| ' + fmt(B[n])) if B else ''))
