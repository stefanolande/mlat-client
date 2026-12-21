#!/usr/bin/env python3
"""Mode A/C pairing PoC: find which altitude (Mode C) goes with a squawk (Mode A),
with one receiver and no MLAT.

A Mode A/C reply is 12 bits with no address and no flag that says "A" or "C".
An SSR radar interrogates A and C in turn while its beam is on an aircraft, so
one aircraft gives a run of replies per code, and the runs overlap in time.
dump1090-fa gives no signal level for Mode A/C, and at cruise many aircraft
share a Mode C code, so one dwell cannot tell the true partner from others.
Across sweeps (several radars, 4-12 s each) the true altitude is there almost
every time and the false ones change. So each squawk keeps a few competing
altitude-and-rate trackers: they score the candidates they catch in their gate,
weighted by how rare that altitude is, and the leader labels the C run of each
dwell. Fast climbs and level-offs are followed through the rate. Speed comes
first: the leader labels from the first dwell. Design:
docs/superpowers/specs/2026-12-19-modeac-tracker-design.md.

Reply timing also pairs them, from the first dwell (the idea of PlanePlotter's
Beamfinder Plus): a radar interrogates on a fixed schedule and one aircraft
answers each interrogation after the same delay, so its A and C replies are
exact interrogation intervals apart, and another aircraft's replies are shifted
by microseconds or more. The radars' C-A intervals are learned live from Mode S
aircraft (Comb). A C reply exactly halfway between two A replies of the squawk
(A, C, A) is a match too, with no learning (midpoint), unless the squawk is
also a valid Mode C code. A timing match scores --timing-w and wins the label
(marked T).

No label if unsure: a label on a busy level (a cruise altitude many aircraft
share) needs a hypothesis score of --min-score, unless timing matches. A low
aircraft whose own C replies are missing gets no label instead of the level of
a cruising aircraft in the same beam.

Mode S aircraft also answer Mode A/C radars. Their Mode S frames (DF5/21
squawk, DF4/20/17 altitude) give the true answer, so --eval scores us.

Input: Beast binary with 12 MHz timestamps from dump1090-fa. dump1090-fa 10.x
decodes Mode A/C when a client asks for it (modeac-auto is on by default), and
we ask on connect.

    ./modeac_pair.py 127.0.0.1:30005 --eval        # live
    nc 127.0.0.1 30005 > cap.bin                    # capture...
    ./modeac_pair.py cap.bin --eval --quiet         # ...and replay
"""
import argparse
import bisect
import socket
import sys
from collections import Counter, defaultdict, deque

CLOCK = 12e6
SPI = 0x0080          # ident bit in dump1090's hex-octal Mode A layout
COMMON = {0x7000, 0x2000, 0x1200, 0x0000, 0x7700, 0x7600, 0x7500}  # shared squawks


# --- Beast ------------------------------------------------------------------

LEN = {0x31: 2, 0x32: 7, 0x33: 14}   # '1' Mode A/C, '2' short, '3' long


def beast_frames(chunks):
    """Yield (type, ticks, signal_byte, payload) from an iterable of byte chunks."""
    frame, esc = None, False
    for chunk in chunks:
        for b in chunk:
            if esc:
                esc = False
                if b != 0x1A:                       # 0x1a + type = frame start
                    frame = bytearray([b]) if b in LEN else None
                    continue
            elif b == 0x1A:
                esc = True
                continue
            if frame is not None:
                frame.append(b)
                if len(frame) == 8 + LEN[frame[0]]:
                    yield frame[0], int.from_bytes(frame[1:7], "big"), frame[7], bytes(frame[8:])
                    frame = None


# --- Mode S / Gillham decoding (ports of dump1090's mode_s.c / mode_ac.c) ------

def crc24(data):
    c = 0
    for b in data:
        c ^= b << 16
        for _ in range(8):
            c = ((c << 1) ^ 0xFFF409 if c & 0x800000 else c << 1) & 0xFFFFFF
    return c


def gillham(code):
    """Hex-octal Mode A/C code -> altitude in 100 ft units, or None if not a valid Mode C."""
    if code & 0xFFFF8889 or not code & 0x00F0:
        return None
    h = 0
    for bit, v in ((0x10, 7), (0x20, 3), (0x40, 1)):
        if code & bit:
            h ^= v
    if h & 5 == 5:
        h ^= 2
    if h > 5:
        return None
    f = 0
    for bit, v in ((0x2, 0xFF), (0x4, 0x7F), (0x1000, 0x3F), (0x2000, 0x1F), (0x4000, 0xF),
                   (0x100, 7), (0x200, 3), (0x400, 1)):
        if code & bit:
            f ^= v
    if f & 1:
        h = 6 - h
    return f * 5 + h - 13


def id13(field):
    """13-bit Mode S identity/altitude field -> hex-octal layout."""
    out = 0
    for src, dst in ((0x1000, 0x10), (0x800, 0x1000), (0x400, 0x20), (0x200, 0x2000), (0x100, 0x40),
                     (0x80, 0x4000), (0x20, 0x100), (0x10, 0x1), (0x8, 0x200), (0x4, 0x2),
                     (0x2, 0x400), (0x1, 0x4)):
        if field & src:
            out |= dst
    return out


def ac13_alt(ac):
    if not ac or ac & 0x40:                  # unknown or metric
        return None
    if ac & 0x10:                            # Q bit: 25 ft steps
        return (((ac & 0x1F80) >> 2) | ((ac & 0x20) >> 1) | (ac & 0xF)) * 25 - 1000
    h = gillham(id13(ac))
    return None if h is None else h * 100


def modec_alt(code):
    """Altitude in ft if this A/C code can be a plausible Mode C reply."""
    if code & SPI:
        return None
    h = gillham(code)
    return h * 100 if h is not None and -1000 <= h * 100 <= 50000 else None


class Truth:
    """Squawk and altitude per Mode S address, from the Mode S frames."""

    def __init__(self):
        self.known, self.sq, self.alt, self.ref, self.rate = set(), {}, {}, {}, {}

    def _alt(self, a, t, alt):
        self.alt[a] = (t, alt)
        ref = self.ref.get(a)
        if ref is None or t - ref[0] > 30:
            self.ref[a] = (t, alt)
        elif t - ref[0] >= 5:
            self.rate[a] = (alt - ref[1]) / (t - ref[0])
            self.ref[a] = (t, alt)

    def add(self, t, m):
        df = m[0] >> 3
        if df in (17, 18) and len(m) == 14:
            if crc24(m):
                return
            a = int.from_bytes(m[1:4], "big")
            self.known.add(a)
            if 9 <= m[4] >> 3 <= 18:
                ac12 = (m[5] << 4) | (m[6] >> 4)
                alt = ac13_alt(((ac12 & 0xFC0) << 1) | (ac12 & 0x3F))
                if alt is not None:
                    self._alt(a, t, alt)
        elif df == 11 and len(m) == 7:
            if crc24(m) < 0x80:                 # remainder = interrogator id
                self.known.add(int.from_bytes(m[1:4], "big"))
        elif df in (4, 5, 20, 21):
            a = crc24(m[:-3]) ^ int.from_bytes(m[-3:], "big")
            if a not in self.known:             # AP address of a garbled frame
                return
            f = ((m[2] & 0x1F) << 8) | m[3]
            if df in (5, 21):
                self.sq[a] = (t, id13(f))
            else:
                alt = ac13_alt(f)
                if alt is not None:
                    self._alt(a, t, alt)

    def lookup(self, t, squawk):
        """(address, (last altitude, carried to t), ft/s) of the one Mode S aircraft with this squawk now."""
        ids = [a for a, (ts, c) in self.sq.items() if c == squawk and t - ts < 60]
        if len(ids) != 1 or ids[0] not in self.alt:
            return None
        ts, alt = self.alt[ids[0]]
        rate = self.rate.get(ids[0], 0.0)       # also carried to t: a fighter climbs 333 ft/s
        return (ids[0], (alt, alt + rate * (t - ts)), rate) if abs(t - ts) < 5 else None


# --- the correlator -----------------------------------------------------------

class Run:
    """Replies with one code, no gap longer than Correlator.gap: one radar dwell."""
    __slots__ = ("code", "start", "last", "n", "owner", "ts")

    def __init__(self, code, t):
        self.code, self.start, self.last, self.n, self.owner, self.ts = code, t, t, 1, None, [t]


class Comb:
    """C-A reply intervals of the radars we hear, learned live from Mode S aircraft.

    A radar interrogates on a fixed (maybe staggered) schedule, and one aircraft answers every
    interrogation after the same delay, so in one dwell its A and C replies are exact
    interrogation intervals apart. Another aircraft's replies are shifted by its own delay.
    Learned from aircraft whose squawk and altitude Mode S gives: peaks of the C-A histogram
    (1 us bins) far above its flat level. A C run with >= min_hits replies on a peak, from
    the squawk's A replies, is a timing match: the same aircraft."""
    W, TOL, MIN_D, K, MIN_PEAK = 12000, 1.5, 1000, 30, 20   # us, us, us, x flat level, count

    def __init__(self, min_hits=2, min_peak=None, every=2000):
        self.min_hits, self.every = min_hits, every
        if min_peak is not None:
            self.MIN_PEAK = min_peak
        self.h, self.total, self.since, self.iv = Counter(), 0, 0, []

    def learn(self, ats, cts):
        for c in cts:
            for a in ats:
                d = (c - a) * 1e6
                if self.MIN_D <= abs(d) <= self.W:      # MIN_D: a formation partner is not a radar
                    self.h[round(d)] += 1
                    self.total += 1
                    self.since += 1
        if self.since >= self.every:
            self.since = 0
            self._peaks()

    def _peaks(self):
        h, flat = self.h, self.total / (2 * (self.W - self.MIN_D))
        s3 = lambda d: h[d - 1] + h[d] + h[d + 1]       # noqa: E731
        iv = []
        for d in sorted(h):
            s = s3(d)
            if (s > self.K * 3 * flat and s >= self.MIN_PEAK and s >= s3(d - 1) and s >= s3(d + 1)
                    and not (iv and d - iv[-1] <= 3)):
                w = [(x, h[x]) for x in range(d - 2, d + 3)]
                iv.append(sum(x * c for x, c in w) / sum(c for _, c in w))
        self.iv = iv
        # ponytail: never forgets; add decay if a radar changes its schedule

    def match(self, ats, cts):
        """True if >= min_hits of the C reply times cts sit on an interval from some A reply in ats."""
        n = 0
        for c in cts:
            for a in ats:
                d = (c - a) * 1e6
                k = bisect.bisect_left(self.iv, d - self.TOL)
                if abs(d) <= self.W and k < len(self.iv) and self.iv[k] <= d + self.TOL:
                    n += 1
                    break
            if n >= self.min_hits:
                return True
        return False


def midpoint(ats, cts, tol=1.5e-6, span=0.012):
    """True if a C reply sits halfway (+-tol) between two A replies of the squawk at most span s apart.

    A radar that interrogates A, C, A in turn puts the aircraft's own C reply exactly between its
    two A replies; another aircraft's C reply is shifted by its different delay. Needs no learning,
    so it also works on radars that Mode S aircraft do not answer. A squawk that is also a valid
    Mode C code fails it: its "A" replies include other aircraft's C replies at that level."""
    ats = sorted(ats)
    for i, a1 in enumerate(ats):
        for a2 in ats[i + 1:]:
            if a2 - a1 > span:
                break
            m = (a1 + a2) / 2
            k = bisect.bisect_left(cts, m - tol)
            if k < len(cts) and cts[k] <= m + tol:
                return True
    return False


class Hyp:
    """One altitude hypothesis of a squawk: alpha-beta altitude (ft) and rate (ft/s), decayed score."""
    __slots__ = ("alt", "rate", "t", "score", "hits", "misses", "last_hit", "n", "cur")

    def __init__(self, alt, t, w, n):
        self.alt, self.rate, self.t, self.score = float(alt), 0.0, t, w
        self.hits, self.misses, self.last_hit, self.n, self.cur = 1, 0, t, n, alt

    def predict(self, t):
        return self.alt + self.rate * (t - self.t)


class Correlator:
    def __init__(self, gap=0.03, min_n=2, win=60.0, max_rate=500.0, rate_slack=100.0, max_hyps=5,
                 misses=4, hold=30.0, decay=0.95, miss_penalty=0.5, alpha=0.7, beta=0.4,
                 truth=None, timing_w=1.5, mid=True, min_score=4.0, busy_w=0.9, low_alt=5000):
        self.gap, self.min_n, self.win = gap, min_n, win
        self.max_rate, self.rate_slack, self.max_hyps = max_rate, rate_slack, max_hyps
        self.misses, self.hold, self.decay, self.miss_penalty = misses, hold, decay, miss_penalty
        self.alpha, self.beta = alpha, beta
        self.open = {}          # code -> Run still receiving replies
        self.closed = deque()   # ended runs, waiting for overlapping runs to end
        self.done = deque()     # finalized runs, kept 1 s as overlap candidates
        self.all = deque()      # (t, smeared altitudes in 100 ft) of every run: the background
        self.bg = Counter()
        self.hyps = defaultdict(list)   # squawk -> [Hyp]
        self.first = {}                 # squawk -> time of its first run
        self.seq = 0                    # creation order, breaks ties deterministically
        self.truth = truth              # Mode S squawk/altitude: teaches the comb, never labels
        self.comb = Comb() if truth is not None and timing_w else None
        # Radars that only low aircraft hear (near Decimomannu: 5557 us, +-105 us stagger) never stand out
        # in the shared comb, which the cruise traffic fills. A second comb learns from Mode S aircraft
        # below low_alt only, and matches only candidates below low_alt, so it cannot touch other labels.
        self.low = Comb(min_peak=8, every=50) if self.comb else None   # few pairs: low traffic is rare
        self.low_alt = low_alt
        self.timing_w = timing_w
        self.mid = mid and bool(timing_w)
        self.min_score, self.busy_w = min_score, busy_w

    def add(self, t, code):
        """Feed one Mode A/C reply; return one event per run of a tracked code that it finalized."""
        for c in [c for c, r in self.open.items() if t - r.last > self.gap]:
            r = self.open.pop(c)
            if r.n >= self.min_n:
                self.closed.append(r)
        r = self.open.get(code)
        if r:
            r.last, r.n = t, r.n + 1
            r.ts.append(t)
        else:
            self.open[code] = Run(code, t)
        return self._finalize(t)

    def flush(self):
        return self.add(float("inf"), -1)

    def _finalize(self, t):
        out, slack = [], self.gap / 2
        while self.closed and t - self.closed[0].last > 2 * self.gap:
            # Runs that overlap are one beam: finalize them together, so that the one-label-per-run
            # rule below sees every squawk in the beam, whatever order their runs ended in.
            first = self.closed.popleft()
            batch = [first] + [p for p in self.closed if p.start <= first.last + slack]
            self.closed = deque(p for p in self.closed if p.start > first.last + slack)
            while self.done and batch[0].start - self.done[0].last > 1:
                self.done.popleft()
            self.done.extend(batch)
            todo = {}                   # squawk -> (first run, candidates); with and without SPI merge
            for r in batch:
                cands = {}              # altitude ft -> overlapping C run
                for p in (*self.closed, *self.done, *self.open.values()):
                    if (p.code != r.code and p.n >= self.min_n
                            and p.start <= r.last + slack and r.start <= p.last + slack):
                        a = modec_alt(p.code)
                        if a is not None:
                            cands[a] = p
                smear = {a // 100 + d for a in cands for d in (-1, 0, 1)}
                self.all.append((r.start, smear))
                self.bg.update(smear)
                while r.start - self.all[0][0] > self.win:
                    self.bg.subtract(self.all.popleft()[1])
                x = r.code & ~SPI
                if x not in COMMON:
                    self.first.setdefault(x, r.start)
                    if x in todo:
                        todo[x][2].update(cands)
                        todo[x][3].extend(r.ts)
                    else:
                        todo[x] = (r, x, cands, list(r.ts))
            events = []
            for r, x, cands, ats in todo.values():
                mid = self.mid and modec_alt(x) is None     # a squawk that can be an altitude: no
                sure = {a for a, p in cands.items()
                        if (self.comb and self.comb.match(ats, p.ts)) or (mid and midpoint(ats, p.ts))
                        or (self.low and a < self.low_alt and self.low.match(ats, p.ts))}
                if self.comb:
                    hit = self.truth.lookup(r.start, x)
                    for a, p in cands.items():  # learn after matching: this dwell does not vote for itself
                        if hit and min(abs(a - v) for v in hit[1]) <= 100:
                            self.comb.learn(ats, p.ts)
                            if self.low and a < self.low_alt:
                                self.low.learn(ats, p.ts)
                events.append(dict(t=r.start, a=x, sure=modec_alt(r.code) is None, first=self.first[x],
                                   cands=sorted(cands), label=self._track(x, r.start, cands, sure)))
            # One C run belongs to one squawk: only the strongest leader that claims it labels it.
            # (A moving aircraft's altitude always looks rare, so every squawk that shares a beam
            # with it grows a hypothesis on it; scoring stays free, labels are exclusive.)
            # ponytail: a run claimed again in a later batch by a stronger leader keeps the earlier label
            claims = {}
            for e in events:
                if e["label"]:
                    run = e["label"]["run"]
                    claims[id(run)] = max(filter(None, (claims.get(id(run)), run.owner, e["label"]["key"])))
            for e in events:
                lab = e["label"]
                if lab:
                    lab["run"].owner = claims[id(lab["run"])]
                    if claims[id(lab["run"])] != lab["key"]:
                        e["label"] = None
            out += events
        out.sort(key=lambda e: e["t"])
        return out

    def _gated(self, h, t, cands):
        """Candidates in h's gate at t, nearest to the prediction first.

        The gate spans from "stopped at the last altitude" to "kept the rate", plus a margin,
        so a level-off or a slow-down keeps the hypothesis; only a reversal falls outside."""
        dt, pred = t - h.t, h.predict(t)
        m = 200 + (self.rate_slack if h.hits >= 2 else self.max_rate) * dt
        lo, hi = min(h.alt, pred) - m, max(h.alt, pred) + m
        return sorted((abs(a - pred), a) for a in cands if lo <= a <= hi)

    def _track(self, x, t, cands, sure=()):
        """Update squawk x's hypotheses with this dwell's candidates; return the leader's label or None.

        The hypotheses of one squawk are alternatives for one aircraft: each takes its own
        nearest candidate in its gate. A candidate in sure (a timing match) scores timing_w
        and wins the label."""
        hs, nall = self.hyps[x], max(len(self.all), 1)
        if not cands:                   # its C run was not decoded: no evidence either way
            return None

        def weight(alt):                # a busy cruise level is worth little, a lone altitude ~1
            return self.timing_w if alt in sure else 1 - self.bg[alt // 100] / nall

        for h in hs:
            g = self._gated(h, t, cands)
            h.cur = g[0][1] if g else None
        taken = {h.cur for h in hs if h.cur is not None}
        for h in hs:
            if h.cur is None:
                h.score = self.decay * h.score - self.miss_penalty
                h.misses += 1
                continue
            dt, pred = t - h.t, h.predict(t)
            if dt >= 0.5:               # same-dwell repeats carry no rate information
                if h.hits == 1:         # two-point start
                    h.rate, h.alt = (h.cur - h.alt) / dt, float(h.cur)
                else:
                    h.rate += self.beta * (h.cur - pred) / dt
                    h.alt = pred + self.alpha * (h.cur - pred)
                h.rate = max(-self.max_rate, min(self.max_rate, h.rate))
                h.t = t
            h.score = self.decay * h.score + weight(h.cur)
            h.hits, h.misses, h.last_hit = h.hits + 1, 0, t
        hs[:] = [h for h in hs if h.misses < self.misses and t - h.last_hit <= self.hold]
        keep = []                       # two hypotheses on one track: keep the stronger
        for h in sorted(hs, key=lambda h: (-h.score, h.n)):
            if not any(h.cur is not None and k.cur == h.cur and abs(k.rate - h.rate) < 50 for k in keep):
                keep.append(h)
        hs[:] = sorted(keep, key=lambda h: h.n)
        for a in sorted((a for a in cands if a not in taken), key=lambda a: (-weight(a), a)):
            w = weight(a)
            if len(hs) >= self.max_hyps:
                low = min(hs, key=lambda h: (h.score, -h.n))
                if low.score >= w and a not in sure:
                    continue
                hs.remove(low)
            self.seq += 1
            hs.append(Hyp(a, t, w, self.seq))
        if not hs:
            return None
        order = sorted(hs, key=lambda h: (h.cur not in sure, -h.score, h.n))   # a timing match first
        lead, *rest = order
        if lead.cur is None:
            return None
        timed = lead.cur in sure
        if not timed and weight(lead.cur) < self.busy_w and lead.score < self.min_score:
            return None                 # unsure: a busy level with little support. A low aircraft whose
            #                             own C replies are missing would get a cruising aircraft's level
        return dict(alt=lead.cur, code=cands[lead.cur].code, rate=lead.rate, timing=timed,
                    lead=lead.score - (rest[0].score if rest else 0.0), run=cands[lead.cur],
                    key=(timed, lead.score, x))


# --- main ---------------------------------------------------------------------

def source(arg):
    host, _, port = arg.rpartition(":")
    if host and port.isdigit():
        s = socket.create_connection((host, int(port)))
        s.sendall(b"\x1a1J")            # Beast setting: Mode A/C on (modeac-auto)
        return iter(lambda: s.recv(65536), b"")
    f = sys.stdin.buffer if arg == "-" else open(arg, "rb")
    return iter(lambda: f.read(65536), b"")


class Score:
    """--eval: labels against Mode S truth, for all aircraft, low ones and climbing/descending ones."""
    GROUPS = ("all", "below 20000 ft", "vertical")

    def __init__(self):
        self.c = {g: Counter() for g in self.GROUPS}
        self.acs = {g: set() for g in self.GROUPS}
        self.first_ok = {}              # address -> s from the squawk's first run to its first correct label

    def add(self, e, truth):
        if e["a"] in COMMON:
            return ""
        hit = truth.lookup(e["t"], e["a"])
        if not hit:
            return ""
        addr, alts, rate = hit
        alt = alts[1]

        def near(a):                    # a level-off makes the carried value overshoot
            return min(abs(a - v) for v in alts) <= 200

        groups = ["all"] + ["below 20000 ft"] * (alt < 20000) + ["vertical"] * (abs(rate) > 10)
        lab = e["label"]
        ok = lab is not None and near(lab["alt"])
        reachable = any(near(a) for a in e["cands"])
        for g in groups:
            c = self.c[g]
            self.acs[g].add(addr)
            c["labels"] += lab is not None
            c["ok"] += ok
            c["timing"] += lab is not None and lab["timing"]
            c["timing ok"] += ok and lab["timing"]
            c["reachable"] += reachable
            c["covered"] += ok and reachable
        if ok:
            self.first_ok.setdefault(addr, e["t"] - e["first"])
        if lab is None:
            return ""
        return f"[{addr:06X} {alt:.0f} ft {rate * 60:+.0f} fpm {'OK' if ok else 'WRONG'}]"

    def report(self):
        print("labels scored against Mode S (correct = within 200 ft):")
        for g in self.GROUPS:
            c, acs = self.c[g], self.acs[g]
            firsts = sorted(self.first_ok[a] for a in acs if a in self.first_ok)
            med = f"{firsts[len(firsts) // 2]:.1f} s" if firsts else "-"
            print(f"  {g}: precision {c['ok']}/{c['labels']}, coverage {c['covered']}/{c['reachable']} dwells,"
                  f" {len(acs)} aircraft, {len(firsts)} with a correct label, first after median {med},"
                  f" timing {c['timing ok']}/{c['timing']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src", help="host:port of a Beast output, a capture file, or -")
    ap.add_argument("--eval", action="store_true", help="score labels against Mode S aircraft")
    ap.add_argument("--quiet", action="store_true", help="print only the summary")
    ap.add_argument("--gap", type=float, default=0.03, help="s of silence that ends a run (%(default)s)")
    ap.add_argument("--min-n", type=int, default=2, help="replies a run needs (%(default)s)")
    ap.add_argument("--win", type=float, default=60, help="s of runs for the background (%(default)s)")
    ap.add_argument("--max-rate", type=float, default=500, help="max vertical rate, ft/s (%(default)s)")
    ap.add_argument("--rate-slack", type=float, default=100,
                    help="gate growth once the rate is known, ft/s (%(default)s)")
    ap.add_argument("--max-hyps", type=int, default=5, help="hypotheses per squawk (%(default)s)")
    ap.add_argument("--misses", type=int, default=4, help="misses in a row that drop a hypothesis (%(default)s)")
    ap.add_argument("--hold", type=float, default=30, help="s without a hit that drop a hypothesis (%(default)s)")
    ap.add_argument("--decay", type=float, default=0.95, help="score kept per dwell (%(default)s)")
    ap.add_argument("--miss-penalty", type=float, default=0.5, help="score lost on a miss (%(default)s)")
    ap.add_argument("--timing-w", type=float, default=1.5,
                    help="score of a timing match; 0 = no timing pairing (%(default)s)")
    ap.add_argument("--no-midpoint", action="store_true", help="no A-C-A midpoint timing matches")
    ap.add_argument("--min-score", type=float, default=4.0,
                    help="score a label on a busy level needs, without a timing match; 0 = off (%(default)s)")
    args = ap.parse_args()

    truth, score = Truth(), Score()
    cor = Correlator(args.gap, args.min_n, args.win, args.max_rate, args.rate_slack, args.max_hyps,
                     args.misses, args.hold, args.decay, args.miss_penalty, truth=truth, timing_w=args.timing_w,
                     mid=not args.no_midpoint, min_score=args.min_score)
    last, count = {}, Counter()             # squawk -> last label
    acs, t0 = 0, None

    def handle(events):
        for e in events:
            tag = score.add(e, truth) if args.eval else ""
            lab = e["label"]
            if lab is None:
                continue
            last[e["a"]] = lab
            count[e["a"]] += 1
            if not args.quiet:
                print(f"{e['t'] - t0:9.3f}  A={e['a']:04x}{'' if e['sure'] else '?'}  C={lab['alt']:6d} ft"
                      f"  {lab['rate'] * 60:+6.0f} fpm  lead {lab['lead']:.2f}{' T' if lab['timing'] else ''} {tag}",
                      flush=True)

    try:
        for typ, ticks, sig, msg in beast_frames(source(args.src)):
            if not ticks:                   # dump1090 heartbeat: '1' frame, time 0, code 0
                continue
            t = ticks / CLOCK
            t0 = t if t0 is None else t0
            if typ == 0x31:
                acs += 1
                handle(cor.add(t, (msg[0] << 8) | msg[1]))
            else:
                truth.add(t, msg)
    except KeyboardInterrupt:
        pass
    handle(cor.flush())

    print(f"\n{acs} Mode A/C replies, {len(last)} codes labelled, {len(truth.known)} Mode S addresses")
    if cor.comb:
        print(f"radar C-A intervals learned (us): {' '.join(f'{d:+.0f}' for d in cor.comb.iv) or 'none'}")
        print(f"  low (below {cor.low_alt} ft): {' '.join(f'{d:+.0f}' for d in cor.low.iv) or 'none'}")
    if args.eval:
        score.report()
    ms = {c for _, c in truth.sq.values()}
    print("\ncodes not seen as a Mode S squawk (? = also a valid Mode C, may be an altitude):")
    for sq, n in count.most_common():
        if sq not in ms:
            lab = last[sq]
            print(f"  {sq:04x}{'' if modec_alt(sq) is None else '?'}  {n:5d} labels  last {lab['alt']} ft"
                  f" {lab['rate'] * 60:+.0f} fpm")


if __name__ == "__main__":
    main()
