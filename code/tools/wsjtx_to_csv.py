#!/usr/bin/env python3
"""Turn WSJT-X's ALL.TXT (every decode it has ever made) into CSV files.

usage: wsjtx_to_csv.py [ALL.TXT] [--grid FN42] [--out decodes]

Writes:
  <out>.csv          one row per decode: time, band, mode, SNR, sender, grid, lat/lon, km
  <out>_stations.csv one row per heard station: first/last heard, count, best SNR, km
"""
import argparse, csv, math, os, re
from collections import defaultdict
from datetime import datetime

GRID_RE = re.compile(r'^[A-R]{2}[0-9]{2}([A-X]{2})?$', re.I)
CALL_RE = re.compile(r'^[A-Z0-9/]*[0-9][A-Z0-9/]*$')   # needs a digit; drops CQ/DX/POTA etc.
LINE_RE = re.compile(r'^(\d{6}_\d{4,6})\s+([\d.]+)\s+Rx\s+(\S+)\s+(-?\d+)\s+(-?[\d.]+)\s+(\d+)\s+(.*)$')
BANDS = [(1.8, 2.0, '160m'), (3.5, 4.0, '80m'), (5.3, 5.4, '60m'), (7.0, 7.3, '40m'),
         (10.1, 10.15, '30m'), (14.0, 14.35, '20m'), (18.068, 18.168, '17m'),
         (21.0, 21.45, '15m'), (24.89, 24.99, '12m'), (28.0, 29.7, '10m')]


def grid_to_latlon(g):
    g = g.upper()
    lon = (ord(g[0]) - 65) * 20 - 180 + int(g[2]) * 2
    lat = (ord(g[1]) - 65) * 10 - 90 + int(g[3])
    if len(g) >= 6:
        lon += (ord(g[4]) - 65) * (2 / 24) + 1 / 24
        lat += (ord(g[5]) - 65) * (1 / 24) + 1 / 48
    else:
        lon += 1; lat += 0.5
    return lat, lon


def km(a, b):
    (la1, lo1), (la2, lo2) = [(math.radians(x), math.radians(y)) for x, y in (a, b)]
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 6371 * 2 * math.asin(math.sqrt(h))


def sender_and_grid(msg):
    """FT8/FT4 messages are '<to> <from> <info>' or 'CQ [modifier] <from> <grid>'."""
    t = msg.split()
    if not t:
        return None, None
    if t[0] == 'CQ':
        rest = t[1:]
        if len(rest) >= 2 and not CALL_RE.match(rest[0]):   # 'CQ DX K1ABC FN42'
            rest = rest[1:]
        call = rest[0] if rest else None
    else:
        call = t[1] if len(t) > 1 else None
    if call:
        call = call.strip('<>')
        if not CALL_RE.match(call.upper()):
            call = None
    grid = t[-1] if len(t) >= 3 and GRID_RE.match(t[-1]) and t[-1].upper() != 'RR73' else None
    return call, grid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('all', nargs='?', default=os.path.expanduser('~/.local/share/WSJT-X/ALL.TXT'))
    ap.add_argument('--grid', default='FN42', help='your grid square (default FN42, Boston)')
    ap.add_argument('--out', default='decodes')
    a = ap.parse_args()
    home = grid_to_latlon(a.grid)

    rows, grids = [], {}
    for line in open(a.all, errors='replace'):
        m = LINE_RE.match(line.strip())
        if not m:
            continue
        ts, mhz, mode, snr, dt, df, msg = m.groups()
        fmt = '%y%m%d_%H%M%S' if len(ts) == 13 else '%y%m%d_%H%M'
        when = datetime.strptime(ts, fmt)
        f = float(mhz)
        band = next((b for lo, hi, b in BANDS if lo <= f <= hi), f'{f:.3f}MHz')
        call, grid = sender_and_grid(msg.strip())
        if call and grid:
            grids[call] = grid          # remember a station's grid once it sends it
        rows.append(dict(utc=when.isoformat(sep=' '), band=band, freq_mhz=f, mode=mode,
                         snr_db=int(snr), dt_s=float(dt), audio_hz=int(df),
                         sender=call or '', message=msg.strip()))

    stations = defaultdict(lambda: dict(first='', last='', count=0, best_snr=-99, bands=set()))
    for r in rows:
        g = grids.get(r['sender'], '')
        r['grid'] = g
        if g:
            lat, lon = grid_to_latlon(g)
            r['lat'], r['lon'], r['km'] = round(lat, 3), round(lon, 3), round(km(home, (lat, lon)))
        else:
            r['lat'] = r['lon'] = r['km'] = ''
        if r['sender']:
            s = stations[r['sender']]
            s['first'] = s['first'] or r['utc']; s['last'] = r['utc']
            s['count'] += 1; s['best_snr'] = max(s['best_snr'], r['snr_db']); s['bands'].add(r['band'])
            s.update(grid=g, lat=r['lat'], lon=r['lon'], km=r['km'])

    cols = ['utc', 'band', 'freq_mhz', 'mode', 'snr_db', 'dt_s', 'audio_hz', 'sender', 'grid', 'lat', 'lon', 'km', 'message']
    with open(a.out + '.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, cols); w.writeheader(); w.writerows(rows)
    with open(a.out + '_stations.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['callsign', 'grid', 'lat', 'lon', 'km', 'decodes', 'best_snr_db', 'bands', 'first_heard_utc', 'last_heard_utc'])
        for c, s in sorted(stations.items(), key=lambda kv: -(kv[1]['km'] or 0)):
            w.writerow([c, s['grid'], s['lat'], s['lon'], s['km'], s['count'], s['best_snr'],
                        ' '.join(sorted(s['bands'])), s['first'], s['last']])
    print(f'{len(rows)} decodes, {len(stations)} stations -> {a.out}.csv, {a.out}_stations.csv')
    far = [(c, s) for c, s in stations.items() if s['km']]
    for c, s in sorted(far, key=lambda kv: -kv[1]['km'])[:10]:
        print(f'  {c:10s} {s["grid"]:6s} {s["km"]:6d} km  best {s["best_snr"]:+d} dB')


if __name__ == '__main__':
    main()
