"""range_link.py -- assert on the range-module Renode check's UART captures.

Usage: python range_link.py <usart1-link.bin> <usart2-tfmini.bin> <usart3-ptgc.bin>

Decodes the range-module -> FC link frames independently of the Rust code
(layout from range-proto/src/link.rs), so an encoder bug cannot hide behind
a matching decoder. Expectations follow the frames injected by
range-module.resc. Exit status is non-zero if any assertion fails.
"""

import math
import sys

SYNC = b"\xA5\x5A"
FRAME_LEN = 16
SRC_PTGC, SRC_TFMINI = 1, 2


def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frames(raw):
    """Split the capture into 16-byte frames; report any stray bytes."""
    out, i, stray = [], 0, 0
    while i < len(raw):
        if raw[i:i + 2] == SYNC and i + FRAME_LEN <= len(raw):
            out.append(raw[i:i + FRAME_LEN])
            i += FRAME_LEN
        else:
            stray += 1
            i += 1
    return out, stray


def u16(f, i):
    return f[i] | f[i + 1] << 8


def decode(f):
    return {
        "crc_ok": crc8_dvb_s2(f[2:15]) == f[15],
        "version": f[2],
        "source": f[3],
        "status": f[4],
        "seq": u16(f, 5),
        "range_mm": f[7] | f[8] << 8 | f[9] << 16 | f[10] << 24,
        "sigma_mm": u16(f, 11),
        "age_ms": u16(f, 13),
    }


def tfmini_sigma_mm(range_m, strength, rate_hz=100.0):
    # Manual section 2.4 fit plus the +/-5 cm accuracy bound as 2 sigma;
    # mirrors range-proto/src/tfmini.rs.
    x, y = math.log10(strength), math.log10(rate_hz)
    rep = max(0.0, 0.9758 - 0.6072 * x + 1.175 * y + 0.09501 * x * x - 0.2904 * x * y) * 0.01
    acc = (0.05 if range_m <= 5.0 else 0.01 * range_m) / 2.0
    return int(math.sqrt(rep * rep + acc * acc) * 1000.0 + 0.5)


class Checker(object):
    def __init__(self):
        self.failed = 0

    def check(self, name, ok, detail=""):
        print("%s %-34s %s" % ("ok   " if ok else "FAIL ", name, detail))
        if not ok:
            self.failed += 1


def main(link_path, tfm_path, lrf_path):
    c = Checker()
    link = open(link_path, "rb").read()
    tfm = open(tfm_path, "rb").read()
    lrf = open(lrf_path, "rb").read()

    c.check("PTGC continuous request", lrf[:8] == bytes([0x55, 0xAA, 0x89, 0xFF, 0xFF, 0xFF, 0xFF, 0x85]),
            lrf[:8].hex(" "))
    c.check("TFmini output-enable command", tfm[:5] == bytes([0x5A, 0x05, 0x07, 0x01, 0x67]), tfm[:5].hex(" "))

    fs, stray = frames(link)
    c.check("link: 7 frames, no stray bytes", len(fs) == 7 and stray == 0, "%d frames, %d stray" % (len(fs), stray))
    ds = [decode(f) for f in fs]
    c.check("link: all CRC-valid, version 1", all(d["crc_ok"] and d["version"] == 1 for d in ds))

    ptgc = [d for d in ds if d["source"] == SRC_PTGC]
    tfm_frames = [d for d in ds if d["source"] == SRC_TFMINI]

    ok = len(ptgc) == 1
    if ok:
        p = ptgc[0]
        # 100 dm; sigma = 0.7 m bound / 2; age = assumed 250 ms + queueing.
        ok = (p["status"], p["seq"], p["range_mm"], p["sigma_mm"]) == (0, 0, 10000, 350) \
            and 250 <= p["age_ms"] <= 260
    c.check("PTGC: 10.0 m, sigma 350 mm, age ~250", ok, str(ptgc))

    exp_sigma = tfmini_sigma_mm(2.5, 1000)
    c.check("TFmini: 6 frames, seq 0..5", [d["seq"] for d in tfm_frames] == list(range(6)),
            str([d["seq"] for d in tfm_frames]))
    c.check("TFmini: 4th is no-return, rest valid", [d["status"] for d in tfm_frames] == [0, 0, 0, 1, 0, 0],
            str([d["status"] for d in tfm_frames]))
    valid = [d for d in tfm_frames if d["status"] == 0]
    c.check("TFmini: 2500 mm, sigma %d mm" % exp_sigma,
            all(d["range_mm"] == 2500 and d["sigma_mm"] == exp_sigma for d in valid),
            str([(d["range_mm"], d["sigma_mm"]) for d in valid]))
    nr = [d for d in tfm_frames if d["status"] == 1]
    c.check("TFmini: no-return carries 0 range/sigma", all(d["range_mm"] == 0 and d["sigma_mm"] == 0 for d in nr))
    # 5.8 ms assumed latency, floored to ms, plus queueing in the firmware.
    c.check("TFmini: age 5..15 ms", all(5 <= d["age_ms"] <= 15 for d in tfm_frames),
            str([d["age_ms"] for d in tfm_frames]))

    return 1 if c.failed else 0


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.stderr.write(__doc__)
        sys.exit(2)
    sys.exit(main(*sys.argv[1:]))
