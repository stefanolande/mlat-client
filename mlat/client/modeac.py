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

The correlator is modeac_pair.py, copied unchanged from radioware-infra tools/modeac at 69e4c3a
(design: docs/superpowers/specs/2026-12-19-modeac-tracker-design.md there). Every receiver must
run the same copy: different code gives different labels.

Never send these frames to a public network: see private_peer().
"""

import ipaddress

import _modes
from mlat.client.modeac_pair import COMMON, SPI, Correlator, Truth, crc24, id13, modec_alt

CLOCK = 12e6
PREFIX = 0xB00000           # B0xxxx: no ICAO allocation (no country in tar1090), xxxx = hex-octal squawk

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


def private_peer(sock):
    """True if sock is connected to a non-global address (LAN, Tailscale, loopback)."""
    return not ipaddress.ip_address(sock.getpeername()[0].split('%')[0]).is_global


class ModeAC:
    def __init__(self, timing_only=False):
        self.truth = Truth()
        self.cor = Correlator(truth=self.truth)
        self.timing_only = timing_only

    def mode_s(self, message):
        """Feed a Mode S frame: it teaches the correlator's comb, never labels."""
        self.truth.add(message.timestamp / CLOCK, bytes(message))

    def reply(self, message):
        """Feed a Mode A/C reply. Return (synthetic frames, fake addresses of squawks seen)."""
        ticks, code = message.timestamp, message.address
        if not ticks:                           # dump1090 heartbeat
            return [], []
        out = []
        x = code & ~SPI
        if modec_alt(code) is None and x not in COMMON:
            out.append(_modes.Message(frame(5, x, x), ticks))
        seen = []
        for e in self.cor.add(ticks / CLOCK, code):
            seen.append(fake_address(e["a"]))
            lab = e["label"]
            if lab and (lab["timing"] or not self.timing_only):
                run = lab["run"]
                m = frame(4, run.code, e["a"])
                out += [_modes.Message(m, round(t * CLOCK)) for t in run.ts]
        return out, seen
