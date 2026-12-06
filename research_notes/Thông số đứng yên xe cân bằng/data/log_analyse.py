import sys, struct
mode, w, trig = (int(x, 16) for x in sys.argv[1:4]); sp = struct.unpack('<f', struct.pack('<I', int(sys.argv[4], 16)))[0]
N = 1600
b = bytes(int(x, 16) for x in sys.stdin.read().split())
ring = [struct.unpack('<hhbbBb', b[i*8:i*8+8]) for i in range(N)]
count = min(w, N); start = w - count
recs = [ring[(start + k) % N] for k in range(count)]
k_trig = trig - start if mode in (0, 1) and (trig or w) else None
print(f'logger mode={mode} ({["done", "recording", "waiting for trigger", "waiting for run end"][mode]}), {count} samples x 5 ms, setpoint {sp:.1f} deg')
if mode in (2, 3):
    print('not triggered yet'); sys.exit()
st = 'DAT'
rel = lambda k: (k - (k_trig or 0)) * 5
# 500 ms summary: swing size, duty range, duty sign flips, wheel speed (counts/s, + = forward)
print('window (ms)       max|err|  duty min..max  flips  wheel L/R cnt/s  sp_off min..max  pos (counts, mean wheel)')
pos = 0
for k0 in range(0, count, 100):
    w_ = recs[k0:k0+100]
    flips = sum(1 for a_, b_ in zip(w_, w_[1:]) if a_[1] * b_[1] < 0)
    sec = len(w_) * 0.005
    pos += sum(r[2] + r[3] for r in w_) / 2
    print(f'{rel(k0):+6d}..{rel(k0+len(w_)):+6d}  {max(abs(r[0]/100-sp) for r in w_):6.1f}  {min(r[1] for r in w_):+5d}..{max(r[1] for r in w_):+5d}  {flips:4d}  {sum(r[2] for r in w_)/sec:+6.0f} {sum(r[3] for r in w_)/sec:+6.0f}   {min(r[5] for r in w_)/10:+4.1f}..{max(r[5] for r in w_)/10:+4.1f}  {pos:+6.0f}')
for k, (p, d, dl, dr, s, so) in enumerate(recs):
    if (k % 10 == 0 and k >= count - 300) or (k_trig is not None and k == k_trig):
        mark = '  <- trigger (> 6 deg)' if k == k_trig else ''
        print(f't={(k - (k_trig or 0))*5:+6d} ms  pitch={p/100:7.2f}  err={p/100-sp:7.2f}  duty={d:+5d}  dL={dl:+3d} dR={dr:+3d}  sp_off={so/10:+4.1f}  {st[s]}{mark}')
# latency, measured from the first |err| > 2 deg
k2 = next((k for k, r in enumerate(recs) if abs(r[0]/100 - sp) > 2), None)
if k2 is None:
    print('no tilt > 2 deg in the log'); sys.exit()
kd = next((k for k in range(k2, count) if abs(recs[k][1]) >= 1), None)
km = next((k for k in range(k2, count) if recs[k][2] != 0 or recs[k][3] != 0), None)
kmax = max(range(count), key=lambda k: abs(recs[k][0]/100 - sp))
rel = lambda k: (k - (k_trig or 0)) * 5
print(f'|err| > 2 deg at {rel(k2):+d} ms, max |err| {abs(recs[kmax][0]/100 - sp):.1f} deg at {rel(kmax):+d} ms')
if km is not None:
    print(f'first wheel motion at {rel(km):+d} ms -> {(km - k2)*5} ms after the 2 deg tilt'
          f' (duty then {recs[km][1]:+d}, wheel dir L{recs[km][2]:+d} R{recs[km][3]:+d})')
else:
    print('no wheel motion recorded')
