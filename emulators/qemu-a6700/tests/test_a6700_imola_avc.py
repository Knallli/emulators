"""Focused test of the H.264 and H.265 writers `a6700-imola-avc.h` / `a6700-imola-hevc.h` of the ILCE-6700 encoder model, no QEMU.

The C header is compiled with the host C compiler and writes SPS, PPS, one IDR and three P pictures.  With ffmpeg on
the host the stream must decode to four frames without a message; without it the NAL structure and the SPS are
parsed here.  Skips without a C compiler.
"""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

HEADER_DIR = Path(__file__).resolve().parents[1] / "hw/misc"

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include "a6700-imola-avc.h"
int main(int argc, char **argv)
{
    ImolaAvc a = { atoi(argv[1]), atoi(argv[2]), 1001, 120000, atoi(argv[3]), atoi(argv[4]) };
    size_t cap = IMOLA_AVC_HEADERS_MAX + imola_avc_slice_max(&a), n;
    uint8_t *buf = malloc(cap);

    if (!imola_avc_valid(&a)) {
        return 1;
    }
    n = imola_avc_headers(&a, buf, cap);
    fwrite(buf, 1, n, stdout);
    n = imola_avc_slice(&a, true, 0, 0, buf, cap);
    fwrite(buf, 1, n, stdout);
    for (unsigned i = 1; i < 4; i++) {
        n = imola_avc_slice(&a, false, 0, i, buf, cap);
        fwrite(buf, 1, n, stdout);
    }
    return 0;
}
"""


def nals(data):
    """Split the 4-byte length framing of the writer."""
    pos, out = 0, []
    while pos < len(data):
        n = int.from_bytes(data[pos:pos + 4], "big")
        out.append(data[pos + 4:pos + 4 + n])
        assert len(out[-1]) == n
        pos += 4 + n
    return out


def unescape(b):
    return b.replace(b"\x00\x00\x03", b"\x00\x00")


class Bits:
    def __init__(self, b):
        self.v, self.pos = int.from_bytes(b, "big"), 0
        self.n = 8 * len(b)

    def u(self, k):
        self.pos += k
        return (self.v >> (self.n - self.pos)) & ((1 << k) - 1)

    def ue(self):
        z = 0
        while not self.u(1):
            z += 1
        return (1 << z) - 1 + (self.u(z) if z else 0)


HEVC_HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include "a6700-imola-hevc.h"
int main(int argc, char **argv)
{
    ImolaHevc h = { atoi(argv[1]), atoi(argv[2]), 1001, 60000, 4, 153, 0, atoi(argv[3]), atoi(argv[4]) };
    size_t cap = IMOLA_HEVC_HEADERS_MAX + imola_hevc_slice_max(&h), n;
    uint8_t *buf = malloc(cap);

    if (!imola_hevc_valid(&h)) {
        return 1;
    }
    n = imola_hevc_headers(&h, buf, cap);
    fwrite(buf, 1, n, stdout);
    n = imola_hevc_slice(&h, true, 0, 0, buf, cap);
    fwrite(buf, 1, n, stdout);
    n = imola_hevc_slice(&h, false, 1, 0, buf, cap);
    fwrite(buf, 1, n, stdout);
    return 0;
}
"""


class ImolaAvcTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "needs a C compiler")
    def test_stream_is_valid(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "h.c").write_text(HARNESS)
            subprocess.run(["cc", "-O2", "-I", str(HEADER_DIR), "-o", str(d / "h"), str(d / "h.c")], check=True)
            for w, h, profile, level in ((1920, 1080, 100, 42), (3840, 2160, 77, 51)):
                data = subprocess.run([str(d / "h"), str(w), str(h), str(profile), str(level)], check=True,
                                      capture_output=True).stdout
                units = nals(data)
                self.assertEqual([u[0] for u in units], [0x67, 0x68, 0x65, 0x41, 0x41, 0x41])
                self.assertTrue(all(b"\x00\x00\x00" not in u and b"\x00\x00\x01" not in u and b"\x00\x00\x02" not in u
                                    for u in units))
                if shutil.which("ffmpeg"):
                    (d / "s.h264").write_bytes(b"".join(b"\x00\x00\x00\x01" + u for u in units))
                    r = subprocess.run(["ffmpeg", "-v", "error", "-i", str(d / "s.h264"), "-f", "null", "-"],
                                       capture_output=True, text=True)
                    self.assertEqual((r.returncode, r.stderr), (0, ""))
                    continue
                b = Bits(unescape(units[0][1:]))
                self.assertEqual((b.u(8), b.u(8), b.u(8), b.ue()), (profile, 0, level, 0))
                if profile >= 100:
                    self.assertEqual((b.ue(), b.ue(), b.ue(), b.u(2)), (1, 0, 0, 0))
                self.assertEqual((b.ue(), b.ue(), b.ue(), b.u(1)), (0, 2, 1, 0))
                mbw, mbh = b.ue() + 1, b.ue() + 1
                self.assertEqual((mbw, mbh), ((w + 15) // 16, (h + 15) // 16))
                # one byte per macroblock in the IDR slice, one skip run in a P slice
                self.assertTrue(mbw * mbh <= len(units[2]) <= mbw * mbh + 16)
                self.assertLess(len(units[3]), 16)

    @unittest.skipUnless(shutil.which("cc"), "needs a C compiler")
    def test_hevc_stream_structure(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "h.c").write_text(HEVC_HARNESS)
            subprocess.run(["cc", "-O2", "-I", str(HEADER_DIR), "-o", str(d / "h"), str(d / "h.c")], check=True)
            for args in ((3840, 2160, 2, 10), (1920, 1080, 1, 8)):
                data = subprocess.run([str(d / "h")] + [str(a) for a in args], check=True, capture_output=True).stdout
                units = nals(data)
                # VPS, SPS, PPS, IDR_N_LP, TRAIL_R (type = bits 1..6 of byte 0, layer 0, temporal id 0)
                self.assertEqual([u[:2] for u in units], [b"\x40\x01", b"\x42\x01", b"\x44\x01", b"\x28\x01", b"\x02\x01"])
                self.assertLess(len(units[3]), 1000)
                self.assertLess(len(units[4]), 100)


if __name__ == "__main__":
    unittest.main()
