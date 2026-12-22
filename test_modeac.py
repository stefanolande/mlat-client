#!/usr/bin/env python3
"""Self-check of the Mode A/C synthetic frames (mlat/client/modeac.py).

Build the extension first: python3 setup.py build_ext --inplace; then python3 test_modeac.py
1. encoding: CRC/AP, the altitude and the squawk decode back, for every code;
2. the reader passes Mode A/C frames older than the last Mode S frame;
3. a replay of a real capture (rasp-gp, 2026-12-19 12:17, 310 s) through the coordinator:
   the frames, their timestamps, determinism, precision against Mode S, and the private-server guard.
"""
import bisect
import lzma
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _modes  # noqa: E402
from mlat.client.coordinator import Aircraft, Coordinator  # noqa: E402
import mlat.client.modeac as modeac  # noqa: E402
from mlat.client.modeac import CLOCK, ModeAC, fake_address, frame, squawk_list  # noqa: E402
from mlat.client.modeac_pair import COMMON, SPI, Truth, ac13_alt, crc24, id13, modec_alt  # noqa: E402

# 1. encoding
codes = [c for c in range(0x8000) if not c & 0x8888]           # the 4096 hex-octal codes
for x in codes:
    m = frame(5, x, x)
    assert len(m) == 7 and m[0] >> 3 == 5 and m[0] & 7 == 0 and m[1] == 0
    assert crc24(m[:4]) ^ int.from_bytes(m[4:], "big") == fake_address(x) == 0xB00000 | x
    msg = _modes.Message(m, 1)
    assert msg.df == 5 and msg.address == fake_address(x)
    assert id13(((m[2] & 0x1F) << 8) | m[3]) == x
    assert frame(5, x | SPI, x) == m                            # ident does not change the bytes
    alt = modec_alt(x)
    if alt is not None:
        m = frame(4, x, 0x2702)
        msg = _modes.Message(m, 1)
        assert msg.df == 4 and msg.address == 0xB02702 and msg.altitude == alt, (hex(x), msg.altitude)
        assert ac13_alt(((m[2] & 0x1F) << 8) | m[3]) == alt
assert squawk_list("0020, 4210-4212,") == {0x0020, 0x4210, 0x4211, 0x4212}
print("encoding ok: 4096 DF5,", sum(modec_alt(x) is not None for x in codes), "DF4")


# 2. reader: a Mode A/C frame 1 ms older than the last Mode S frame comes through
def beast(typ, ticks, payload):
    return (b"\x1a" + typ + (ticks.to_bytes(6, "big") + b"\0" + payload).replace(b"\x1a", b"\x1a\x1a"))


df11 = bytes([0x5D, 0x4C, 0xAE, 0x9C])
df11 += crc24(df11).to_bytes(3, "big")
r = _modes.Reader(_modes.BEAST)
r.modeac_filter = None
r.default_filter = [True] * 32
_, msgs, _ = r.feed(beast(b"2", 12000000, df11) + beast(b"1", 12000000 - 12000, b"\x27\x02"))
assert [m.df for m in msgs] == [11, _modes.DF_MODEAC] and msgs[1].address == 0x2702, msgs
print("reader ok")


# 3. replay through the coordinator
class Sock:
    def __init__(self, ip):
        self.ip = ip

    def getpeername(self):
        return (self.ip, 31090)


class Server:
    def __init__(self, ip):
        self.socket, self.udp_transport, self.sent = Sock(ip), None, []

    def send_mlat(self, m):
        self.sent.append((bytes(m), m.timestamp))

    def __getattr__(self, name):                # send_seen, send_lost, ...: not needed here
        return lambda *a, **k: None


class Receiver:
    state = 'ready'

    def __init__(self):
        self.default_filter, self.modeac_all = [False] * 32, False
        self.default_filter[17] = True

    def update_filter(self, s):
        pass

    def update_modeac_filter(self, s):
        pass

    def recent_aircraft(self):
        return set()


here = os.path.dirname(os.path.abspath(__file__))
data = lzma.decompress(open(os.path.join(here, "testdata", "gp2-20261219-1217-ryr50xf.bin.xz"), "rb").read())


HOLD = modeac.MODE_S_HOLD


def replay(ip="127.0.0.1", drop=0.0, seed=0, timing_only=False, hold=float("-inf"), allow=(), send_modes=False):
    """Frames sent to a server at ip; drop a share of the Mode A/C replies (another receiver).
    hold -inf: Mode S aircraft's squawks are sent too, so that Mode S can score them."""
    modeac.MODE_S_HOLD = hold
    rcv, srv = Receiver(), Server(ip)
    cor = Coordinator(rcv, srv, [], CLOCK, True, True, 0, modeac_synthetic=True, modeac_timing_only=timing_only,
                      modeac_allow=allow, modeac_send_modes=send_modes)
    cor.server_connected()
    cor.server_start_sending({fake_address(x) for x in codes})          # the server wants all of them
    reader = _modes.Reader(_modes.BEAST)
    reader.modeac_filter = None if rcv.modeac_all else set()
    reader.default_filter = rcv.default_filter
    reader.specific_filter = [None] * 32
    rnd, acs, i = random.Random(seed), set(), 0
    while i < len(data):
        n, msgs, _ = reader.feed(data[i:i + 65536])
        if not n:
            break
        i += n
        if drop:
            msgs = [m for m in msgs if m.df != _modes.DF_MODEAC or rnd.random() >= drop]
        acs.update(m.timestamp for m in msgs if m.df == _modes.DF_MODEAC)
        cor.input_received_messages(msgs)
    return srv.sent, acs, cor


sent, acs, cor = replay()
df4 = [(m, t) for m, t in sent if m[0] >> 3 == 4]
df5 = [(m, t) for m, t in sent if m[0] >> 3 == 5]
print(f"replay: {len(df5)} DF5, {len(df4)} DF4 frames, {len({m for m, _ in df4})} distinct DF4,"
      f" {len({m[4:] for m, _ in sent})} fake addresses")
assert len(df5) > 10000 and len(df4) > 10000
assert all(t in acs for _, t in sent), "a frame must carry the timestamp of a Mode A/C reply"
assert all(_modes.Message(m, 1).address >> 16 == 0xB0 for m, _ in sent)
assert not any(_modes.Message(m, 1).address & 0xFFFF in COMMON | modeac.SHARED for m, _ in sent), "shared squawk sent"
assert replay()[0] == sent, "not deterministic"

# DF4 altitudes against Mode S truth (the squawk's one Mode S aircraft, within 200 ft)
truth, ok, n = Truth(), 0, 0
reader = _modes.Reader(_modes.BEAST)
reader.default_filter = [True] * 32
i, events = 0, []
while i < len(data):
    k, msgs, _ = reader.feed(data[i:i + 65536])
    if not k:
        break
    i += k
    events += [(m.timestamp, 0, bytes(m)) for m in msgs if m.df != _modes.DF_MODEAC]
events += [(t, 1, m) for m, t in df4]
for t, kind, m in sorted(events):                       # truth up to each frame's time
    if kind == 0:
        truth.add(t / CLOCK, m)
        continue
    msg = _modes.Message(m, t)
    hit = truth.lookup(t / CLOCK, msg.address & 0xFFFF)
    if hit:
        n += 1
        ok += min(abs(msg.altitude - v) for v in hit[1]) <= 200
print(f"DF4 altitude right for {ok}/{n} frames of Mode S aircraft ({ok / n:.0%})")
assert n > 5000 and ok >= 0.85 * n

# Another receiver that misses 20% of the replies: share of its DF4 frames that the first one also
# made (same bytes, same reply). Information only: real receivers also hear different radars.
other = {(m, t) for m, t in replay(drop=0.2, seed=1)[0] if m[0] >> 3 == 4}
same = len(other & set(df4))
print(f"agreement with a receiver that misses 20% of replies: {same}/{len(other)} DF4 ({same / len(other):.0%})")

t_only = [m for m, _ in replay(timing_only=True)[0] if m[0] >> 3 == 4]
print(f"--modeac-timing-only: {len(t_only)} DF4 frames")
assert 0 < len(t_only) < len(df4)

# guard: nothing goes to a server on a global address
assert replay(ip="8.8.8.8")[0] == []
assert replay(ip="100.101.102.103")[0] == sent         # Tailscale CGNAT is not global

# Default: no frame for a squawk that a Mode S aircraft had in the last HOLD s (DF5/DF21 times
# from the same capture). Frames before its first DF5/DF21 still go: the aircraft is not known yet.
kept, _, kcor = replay(hold=HOLD)
ms = {}                                 # squawk -> times of its Mode S aircraft's DF5/DF21
probe = ModeAC()
i = 0
reader = _modes.Reader(_modes.BEAST)
reader.default_filter = [True] * 32
while i < len(data):
    k, msgs, _ = reader.feed(data[i:i + 65536])
    if not k:
        break
    i += k
    for m in msgs:
        if m.df in (5, 21):
            probe.mode_s(m)
            if probe.mode_s_sq.get(probe.truth.sq.get(m.address, (0, -1))[1]) == m.timestamp / CLOCK:
                ms.setdefault(probe.truth.sq[m.address][1], []).append(m.timestamp / CLOCK)
        elif m.df != _modes.DF_MODEAC:
            probe.mode_s(m)
leak = blocked = 0
for m, t in kept:
    ts = ms.get(_modes.Message(m, 1).address & 0xFFFF, [])
    k = bisect.bisect_right(ts, t / CLOCK)
    blocked += bool(k and t / CLOCK - ts[k - 1] < HOLD)
    leak += bool(ts) and not k
print(f"Mode S squawks blocked: {len(kept)} of {len(sent)} frames sent, {len({m[4:] for m, _ in kept})} fake addresses;"
      f" {leak} sent before the aircraft's first DF5/DF21, {blocked} after it")
assert blocked == 0 and len(kept) < len(sent) / 2

# --modeac-send-modes: the Mode S aircraft's squawks go out too, as with no hold.
assert replay(hold=HOLD, send_modes=True)[0] == sent

# A squawk that is a valid Mode C code is sent only if allowed: 5424 is FL380, a busy level.
assert not any(modec_alt(_modes.Message(m, 1).address & 0xFFFF) is not None for m, _ in kept + sent)
fl380 = [m for m, _ in replay(hold=HOLD, allow={0x5424})[0] if _modes.Message(m, 1).address == 0xB05424]
n5 = sum(m[0] >> 3 == 5 for m in fl380)       # DF5 only from replies with SPI: only an A reply has it
print(f"allowed 5424 (FL380): {len(fl380)} frames, {n5} of them DF5")
assert fl380 and n5 < len(fl380) / 10

# Clock sync: the Mode S messages of a requested aircraft with good ADS-B go only to our own server.
for ip, count in (("100.101.102.103", 1), ("8.8.8.8", 0)):
    server = Server(ip)
    co = Coordinator(Receiver(), server, [], CLOCK, True, False, 900, modeac_synthetic=True)
    co.server_connected()
    m = _modes.Message(df11, 1)
    ac = co.aircraft[m.address] = Aircraft(m.address)
    ac.messages, ac.adsb_good = 20, True
    co.received_df11(m, 0)
    ac.requested = False
    co.received_df11(m, 0)
    assert len(server.sent) == count, (ip, server.sent)
print("ok")
