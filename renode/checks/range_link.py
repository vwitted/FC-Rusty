"""range_link.py -- assert on the range-module Renode check's UART captures.

Usage: python range_link.py <usart1-link.bin> <usart2-tfmini.bin> <usart3-ptgc.bin>

Decodes the range-module -> FC link frames (version 2) independently of the
Rust code (layout from range-proto/src/link.rs), so an encoder bug cannot
hide behind a matching decoder. Expectations follow the frames injected by
range-module.resc. Exit status is non-zero if any assertion fails.
"""

import math
import sys

SYNC = b"\xA5\x5A"
FRAME_LEN = 16
VERSION = 2
KIND_RANGE, KIND_STATUS = 1, 2
SRC_PTGC, SRC_TFMINI = 1, 2
ABSENT, NO_TARGET, IN_RANGE, SILENT = 0, 1, 2, 3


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
    d = {"crc_ok": crc8_dvb_s2(f[2:15]) == f[15], "version": f[2], "kind": f[3], "seq": u16(f, 5)}
    if f[3] == KIND_RANGE:
        d.update(source=f[4], range_mm=f[7] | f[8] << 8 | f[9] << 16 | f[10] << 24,
                 sigma_mm=u16(f, 11), age_ms=u16(f, 13))
    elif f[3] == KIND_STATUS:
        d.update(reserved=f[4], health=list(f[7:15]))
    return d


def tfmini_sigma_mm(range_m, strength, rate_hz=100.0):
    # Manual section 2.4 fit, the +/-5 cm accuracy bound as 2 sigma and 1 cm
    # quantisation; mirrors range-proto/src/tfmini.rs.
    x, y = math.log10(strength), math.log10(rate_hz)
    rep = max(0.0, 0.9758 - 0.6072 * x + 1.175 * y + 0.09501 * x * x - 0.2904 * x * y) * 0.01
    acc = (0.05 if range_m <= 5.0 else 0.01 * range_m) / 2.0
    quant_var = 0.01 * 0.01 / 12.0
    return int(math.sqrt(rep * rep + acc * acc + quant_var) * 1000.0 + 0.5)


def ptgc_sigma_mm(range_m):
    # Datasheet bound as 2 sigma and 0.1 m quantisation; mirrors ptgc12x.rs.
    acc = (0.7 if range_m <= 100.0 else 0.7 + 0.004 * range_m) / 2.0
    return int(math.sqrt(acc * acc + 0.1 * 0.1 / 12.0) * 1000.0 + 0.5)


class Checker(object):
    def __init__(self):
        self.failed = 0

    def check(self, name, ok, detail=""):
        print("%s %-38s %s" % ("ok   " if ok else "FAIL ", name, detail))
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
    ds = [decode(f) for f in fs]
    c.check("link: frames found, no stray bytes", len(fs) > 0 and stray == 0, "%d frames, %d stray" % (len(fs), stray))
    c.check("link: all CRC-valid, version 2", bool(ds) and all(d["crc_ok"] and d["version"] == VERSION for d in ds))
    c.check("link: only range and status kinds", all(d["kind"] in (KIND_RANGE, KIND_STATUS) for d in ds))

    ranges = [d for d in ds if d["kind"] == KIND_RANGE]
    statuses = [d for d in ds if d["kind"] == KIND_STATUS]
    ptgc = [d for d in ranges if d["source"] == SRC_PTGC]
    tfm_frames = [d for d in ranges if d["source"] == SRC_TFMINI]

    # 100 dm; age = assumed 250 ms latency + queueing.
    exp_p = ptgc_sigma_mm(10.0)
    ok = len(ptgc) == 1 and (ptgc[0]["seq"], ptgc[0]["range_mm"], ptgc[0]["sigma_mm"]) == (0, 10000, exp_p) \
        and 250 <= ptgc[0]["age_ms"] <= 260
    c.check("PTGC: 10.0 m, sigma %d mm, age ~250" % exp_p, ok, str(ptgc))

    # Six TFmini frames injected, one of them no-return: five range frames,
    # seq counting range frames only.
    exp_t = tfmini_sigma_mm(2.5, 1000)
    c.check("TFmini: 5 range frames, seq 0..4", [d["seq"] for d in tfm_frames] == list(range(5)),
            str([d["seq"] for d in tfm_frames]))
    c.check("TFmini: 2500 mm, sigma %d mm" % exp_t,
            bool(tfm_frames) and all(d["range_mm"] == 2500 and d["sigma_mm"] == exp_t for d in tfm_frames),
            str(sorted(set((d["range_mm"], d["sigma_mm"]) for d in tfm_frames))))
    # 5.8 ms assumed latency (rounded up to the 125 us tick), floored to ms,
    # plus queueing in the firmware.
    c.check("TFmini: age 5..15 ms", bool(tfm_frames) and all(5 <= d["age_ms"] <= 15 for d in tfm_frames),
            str([d["age_ms"] for d in tfm_frames]))

    # Status every 200 ms over a 0.45 s run: frames at ~0.2 s and ~0.4 s.
    c.check("status: >= 2 frames, seq 0, 1, ..", len(statuses) >= 2 and
            [d["seq"] for d in statuses] == list(range(len(statuses))), str([d["seq"] for d in statuses]))
    c.check("status: health codes valid, slots 3..8 absent",
            bool(statuses) and all(all(h <= SILENT for h in d["health"]) and d["health"][2:] == [ABSENT] * 6
                                   and d["reserved"] == 0 for d in statuses),
            str([d["health"][:2] for d in statuses]))
    last = statuses[-1]["health"] if statuses else None
    c.check("status: last shows PTGC and TFmini in range",
            last is not None and last[SRC_PTGC - 1] == IN_RANGE and last[SRC_TFMINI - 1] == IN_RANGE, str(last))

    return 1 if c.failed else 0


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.stderr.write(__doc__)
        sys.exit(2)
    sys.exit(main(*sys.argv[1:]))
