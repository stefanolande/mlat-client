# -*- mode: python; indent-tabs-mode: nil -*-

"""Mode A/C replies as synthetic Mode S frames, for our own mlat-server only.

A Mode A/C reply has no address, so mlat-server cannot use it. Here each reply becomes a short
Mode S frame with a fake address made from the squawk:

  - an A reply (a code that cannot be a Mode C altitude) -> DF5, ID = the squawk, at once;
  - each reply of a C run that the correlator labels with squawk X -> DF4, AC = the altitude of
    the C reply's own code (25 ft encoding), when the run ends (about 0.1 s later).

mlat-server groups copies by their exact bytes, so the bytes depend only on the reply and its
label: FS, DR and UM are 0, the SPI bit is dropped, and the AC field comes from the reply code,
not from the tracker's altitude. Receivers that label a reply differently make different bytes, and their
copies do not group. The timestamp is that of the original reply.

The correlator is modeac_pair.py, copied unchanged from radioware-infra tools/modeac at a44dfb2
(design: docs/superpowers/specs/2026-12-19-modeac-tracker-design.md there). Every receiver must
run the same copy: different code gives different labels.

A squawk that a Mode S aircraft (DF5/DF21, so ADS-B aircraft too) had in the last MODE_S_HOLD s is
not sent and not reported as seen: that aircraft is on the map already. The correlator still tracks
it, so that its C runs are not given to another squawk. send_modes (--modeac-send-modes, for tests)
sends them too, so that the MLAT and DF4 results can be checked against the aircraft's ADS-B.

Squawk 1000 is never sent: in Europe it is the Mode S conspicuity code of many aircraft at once.

A squawk that is also a valid Mode C code (5424 = FL380) is not sent either, unless it is in
allow: most of its "replies" are the altitude replies of every aircraft at that level.

Never send these frames to a public network: see private_peer().
"""

import ipaddress

import _modes
from mlat.client.modeac_pair import COMMON, SPI, Correlator, Truth, crc24, id13, modec_alt

CLOCK = 12e6
PREFIX = 0xB00000           # B0xxxx: no ICAO allocation (no country in tar1090), xxxx = hex-octal squawk
MODE_S_HOLD = 300.0         # s a squawk stays blocked after its Mode S aircraft's last DF5/DF21
SHARED = {0x1000}           # never sent: Mode S conspicuity code, many aircraft at once

# hex-octal code -> 13-bit ID13 field (M = 0)
TO13 = {id13(f): f for f in range(1 << 13) if not f & 0x40}


def fake_address(squawk):
    """Squawk 1430 (0x1430) -> 0xB01430."""
    return PREFIX | squawk


def ac13(code):
    """AC13 field with Q = 1 (25 ft steps) for the altitude of Mode C code. Not Gillham (Q = 0):
    mlat-server's and mlat-client's Gillham decoders disagree with dump1090's (C2 alone is invalid
    there), and dump1090's matches the Mode S altitudes."""
    n = (modec_alt(code) + 1000) // 25
    return ((n & 0x7E0) << 2) | ((n & 0x10) << 1) | 0x10 | (n & 0xF)


def frame(df, code, squawk):
    """Short frame, AP = CRC xor fake address: DF5 with ID = squawk code, or DF4 with the altitude of Mode C code."""
    field = TO13[code & ~SPI] if df == 5 else ac13(code)
    m = bytes([df << 3, 0, field >> 8, field & 0xFF])
    return m + (crc24(m) ^ fake_address(squawk)).to_bytes(3, "big")


def squawk_list(s):
    """'0020,4210-4230' (octal squawks and ranges) -> set of hex-octal codes."""
    out = set()
    for item in filter(None, s.split(',')):
        lo, _, hi = item.strip().partition('-')
        out.update(int(format(n, '04o'), 16) for n in range(int(lo, 8), int(hi or lo, 8) + 1))
    return out


def private_peer(sock):
    """True if sock is connected to a non-global address (LAN, Tailscale, loopback)."""
    return not ipaddress.ip_address(sock.getpeername()[0].split('%')[0]).is_global


class ModeAC:
    def __init__(self, timing_only=False, allow=(), send_modes=False):
        self.truth = Truth()
        self.cor = Correlator(truth=self.truth)
        self.timing_only = timing_only
        self.mode_s_sq = {}                     # squawk -> s of the last DF5/DF21 with it
        self.allow = set(allow)                 # squawks to send although they are valid Mode C codes
        self.send_modes = send_modes            # test: send Mode S aircraft's squawks too

    def mode_s(self, message):
        """Feed a Mode S frame: it teaches the correlator's comb and blocks its squawk, never labels."""
        t = message.timestamp / CLOCK
        self.truth.add(t, bytes(message))
        if message.df in (5, 21):
            hit = self.truth.sq.get(message.address)    # set only if the AP address is a known aircraft
            if hit and hit[0] == t:
                self.mode_s_sq[hit[1]] = t

    def blocked(self, squawk, t):
        """True if squawk is shared, a Mode S aircraft's (unless send_modes), or a valid Mode C code not in allow."""
        # ponytail: also blocks a Mode A/C-only aircraft that gets the same squawk within MODE_S_HOLD
        return (squawk in SHARED
                or not self.send_modes and t - self.mode_s_sq.get(squawk, -MODE_S_HOLD) < MODE_S_HOLD
                or (modec_alt(squawk) is not None and squawk not in self.allow))

    def reply(self, message):
        """Feed a Mode A/C reply. Return (synthetic frames, fake addresses of squawks seen)."""
        ticks, code = message.timestamp, message.address
        if not ticks:                           # dump1090 heartbeat
            return [], []
        out, t = [], ticks / CLOCK
        x = code & ~SPI
        if modec_alt(code) is None and x not in COMMON and not self.blocked(x, t):
            out.append(_modes.Message(frame(5, x, x), ticks))
        seen = []
        for e in self.cor.add(t, code):
            if self.blocked(e["a"], t):
                continue
            seen.append(fake_address(e["a"]))
            lab = e["label"]
            if lab and (lab["timing"] or not self.timing_only):
                run = lab["run"]
                m = frame(4, run.code, e["a"])
                out += [_modes.Message(m, round(t * CLOCK)) for t in run.ts]
        return out, seen
