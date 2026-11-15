import zipfile, sys, re, json, statistics

path = sys.argv[1]
z = zipfile.ZipFile(path)
meta = z.read("metadata").decode("utf-8", "replace")
m = re.search(r"samplerate\s*=\s*(\d+)\s*(MHz|kHz|Hz)?", meta)
rate = 12_000_000
if m:
    v = int(m.group(1)); unit = (m.group(2) or "Hz")
    rate = v * {"MHz": 1_000_000, "kHz": 1_000, "Hz": 1}[unit]
us_per_sample = 1_000_000.0 / rate

chunks = sorted((n for n in z.namelist() if re.match(r"logic-1-\d+", n)),
                key=lambda s: int(s.rsplit("-", 1)[1]))
data = b"".join(z.read(n) for n in chunks)
n = len(data)
print("samplerate = %d Hz (%.6f us/sample)" % (rate, us_per_sample))
print("samples    = %d  (%.3f ms)" % (n, n * us_per_sample / 1000.0))
print("chunks     = %d" % len(chunks))

# low nibble: bit0=D0(Q1/PA6) ... bit3=D3(Q4/PB1)
edges = [[] for _ in range(4)]
prev = data[0] & 0x0F
for i in range(1, n):
    cur = data[i] & 0x0F
    if cur != prev:
        diff = cur ^ prev
        for ch in range(4):
            if diff & (1 << ch):
                edges[ch].append((i, 1 if cur & (1 << ch) else 0))
        prev = cur

for ch in range(4):
    print("Q%d edges=%d first=%s" % (ch + 1, len(edges[ch]), edges[ch][:3]))

# rising edges of Q1 define periods
rises0 = [idx for idx, lv in edges[0] if lv == 1]
periods = [b - a for a, b in zip(rises0, rises0[1:])]
print("\n=== PERIOD (Q1 rising-to-rising) ===")
print("count=%d  mean=%.3f us  min=%.3f us  max=%.3f us  freq=%.4f Hz"
      % (len(periods), statistics.mean(periods) * us_per_sample,
         min(periods) * us_per_sample, max(periods) * us_per_sample,
         1_000_000.0 / (statistics.mean(periods) * us_per_sample)))

# pulse widths per channel, paired rising->falling
widths = [[] for _ in range(4)]
for ch in range(4):
    open_idx = None
    for idx, lv in edges[ch]:
        if lv == 1:
            open_idx = idx
        elif open_idx is not None:
            widths[ch].append((open_idx, idx - open_idx))
            open_idx = None

# align each channel's pulses to Q1 cycles
print("\n=== EDGE ALIGNMENT (rise offset vs Q1, samples / us) ===")
for ch in range(1, 4):
    r = [idx for idx, lv in edges[ch] if lv == 1]
    offs = []
    for idx in r[:40]:
        near = min(rises0, key=lambda x: abs(x - idx))
        offs.append(idx - near)
    print("Q%d: max|offset|=%d samples (%.3f us), mean=%.2f"
          % (ch + 1, max(abs(o) for o in offs), max(abs(o) for o in offs) * us_per_sample,
             statistics.mean(offs)))

# per-cycle table of widths (us)
W = [[round(w * us_per_sample, 2) for _, w in widths[ch]] for ch in range(4)]
k = min(len(x) for x in W)
print("\n=== PER-CYCLE PULSE WIDTHS (us), first %d cycles ===" % min(k, 14))
print("cycle   Q1      Q2      Q3      Q4")
for i in range(min(k, 14)):
    print("%3d  %8.2f %8.2f %8.2f %8.2f" % (i + 1, W[0][i], W[1][i], W[2][i], W[3][i]))

# stable window: >=3 consecutive cycles where all four widths are identical
print("\n=== STABLE WINDOWS (>=4 consecutive identical cycles) ===")
start = None
for i in range(k):
    row = tuple(W[c][i] for c in range(4))
    same_as_prev = (i > 0 and all(W[c][i] == W[c][i - 1] for c in range(4)))
    if same_as_prev and start is None:
        start = i - 1
    if not same_as_prev and start is not None:
        if i - start >= 4:
            print("cycles %d..%d : Q1=%.2f Q2=%.2f Q3=%.2f Q4=%.2f us"
                  % (start + 1, i, W[0][i - 1], W[1][i - 1], W[2][i - 1], W[3][i - 1]))
        start = None
if start is not None and k - start >= 4:
    print("cycles %d..%d : Q1=%.2f Q2=%.2f Q3=%.2f Q4=%.2f us"
          % (start + 1, k, W[0][k - 1], W[1][k - 1], W[2][k - 1], W[3][k - 1]))

# slew increments
print("\n=== SLEW INCREMENT (Q1 consecutive cycles, us) ===")
incs = [round(W[0][i + 1] - W[0][i], 2) for i in range(min(k - 1, 30))]
print(incs)
nz = [x for x in incs if abs(x) > 0.5]
print("non-zero increments: %s" % sorted(set(nz)))

result = {
    "samplerate_hz": rate,
    "samples": n,
    "duration_ms": round(n * us_per_sample / 1000.0, 3),
    "period_us_mean": round(statistics.mean(periods) * us_per_sample, 3),
    "period_us_min": round(min(periods) * us_per_sample, 3),
    "period_us_max": round(max(periods) * us_per_sample, 3),
    "freq_hz": round(1_000_000.0 / (statistics.mean(periods) * us_per_sample), 4),
    "cycles": k,
    "first_rows": [[W[c][i] for c in range(4)] for i in range(min(k, 14))],
}
out = sys.argv[2] if len(sys.argv) > 2 else None
if out:
    with open(out, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    print("\nJSON -> " + out)
