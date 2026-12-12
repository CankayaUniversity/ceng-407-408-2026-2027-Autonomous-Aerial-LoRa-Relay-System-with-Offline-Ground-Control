"""SRTM 1" (.hgt / .hgt.gz) karosundan sahne için ENU yükseklik ızgarası üretir.

Kullanım:  python tools/dem/crop_srtm.py N39E032.hgt.gz scenes/cankaya_dem.csv
Karo:      https://s3.amazonaws.com/elevation-tiles-prod/skadi/N39/N39E032.hgt.gz
           (SRTM, NASA/USGS, kamu malı; Tilezen/AWS Open Data aynası). Bir kez indirilir;
           simülasyon çalışırken internet gerekmez.
Çıktı:     satır 0 = güney kenarı (originN), sütun 0 = batı kenarı (originE); değerler sahne
           orijinindeki yüksekliğe göre metre. Sahne JSON'unda: "terrain": {"gridCsv": ...,
           "cellSize": 20, "originE": -700, "originN": -700}, "origin": {"alt": <ref>}.
"""
import sys, gzip, math, struct
src, out = sys.argv[1], sys.argv[2]
lat0, lon0 = 39.8193731, 32.5633509      # scene ENU origin (scenes/cankaya-campus.json)
half, cell = 700.0, 20.0                  # grid covers [-half, half] in E and N
R = 6378137.0
coslat = math.cos(math.radians(lat0))
raw = (gzip.open(src) if src.endswith('.gz') else open(src, 'rb')).read()
N = int(math.isqrt(len(raw) // 2)); assert N * N * 2 == len(raw), N
import os, re
m = re.search(r'([NS])(\d+)([EW])(\d+)', os.path.basename(src))
tile_lat = int(m.group(2)) * (1 if m.group(1) == 'N' else -1)   # SW corner of the tile
tile_lon = int(m.group(4)) * (1 if m.group(3) == 'E' else -1)
def h(r, c):
    v = struct.unpack_from('>h', raw, 2 * (r * N + c))[0]
    if v == -32768: raise ValueError(f'void at {r},{c}')
    return v
def sample(lat, lon):
    fr = (tile_lat + 1 - lat) * (N - 1); fc = (lon - tile_lon) * (N - 1)
    r0, c0 = int(fr), int(fc); tr, tc = fr - r0, fc - c0
    return (h(r0, c0) * (1 - tc) + h(r0, c0 + 1) * tc) * (1 - tr) + (h(r0 + 1, c0) * (1 - tc) + h(r0 + 1, c0 + 1) * tc) * tr
n = int(round(2 * half / cell)) + 1
grid = []
for j in range(n):                         # row 0 = south edge (originN), increasing north
    north = -half + j * cell
    row = []
    for i in range(n):
        east = -half + i * cell
        lat = lat0 + math.degrees(north / R); lon = lon0 + math.degrees(east / (R * coslat))
        row.append(sample(lat, lon))
    grid.append(row)
ref = sample(lat0, lon0)
flat = [v for r in grid for v in r]
print(f'tile {N}x{N}; grid {n}x{n} @ {cell} m; origin ASL {ref:.1f} m; min {min(flat):.1f} max {max(flat):.1f} ASL')
with open(out, 'w', encoding='utf-8') as f:
    for r in grid: f.write(','.join(f'{v - ref:.2f}' for v in r) + '\n')
print('ref', round(ref, 2))
