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
    static ImolaHevcSrc src;            /* grey, the picture without a source */
    static ImolaHevcRec rec;

    for (size_t i = 0; i < IMOLA_HEVC_GRID * IMOLA_HEVC_GRID; i++) {
        src.y[i] = src.c[0][i] = src.c[1][i] = 1 << (h.depth - 1);
    }

    n = imola_hevc_slice(&h, true, 0, 0, &src, &rec, buf, cap);
    fwrite(buf, 1, n, stdout);
    src.y[0] = 500;                     /* one changed block */
    n = imola_hevc_slice(&h, false, 1, 0, &src, &rec, buf, cap);
    fwrite(buf, 1, n, stdout);
    return 0;
}
"""

PICTURE_HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include "a6700-imola-hevc.h"
static ImolaHevcSrc src;
static ImolaHevcRec rec;
int main(void)
{
    ImolaHevc h = { 320, 192, 1001, 60000, 4, 153, 0, 2, 10 };
    size_t cap = IMOLA_HEVC_HEADERS_MAX + imola_hevc_slice_max(&h), n;
    uint8_t *buf = malloc(cap);
    FILE *es = fopen("es", "wb"), *ref = fopen("ref", "wb");
    static const uint8_t order[6] = { 0, 2, 1, 4, 3, 5 };

    n = imola_hevc_headers(&h, buf, cap);
    fwrite(buf, 1, n, es);
    for (unsigned t = 0; t < 6; t++) {
        for (unsigned y = 0; y < 6; y++) {
            for (unsigned x = 0; x < 10; x++) {
                /* bars, a box that moves, and noise (large levels) in the first row */
                size_t at = y * IMOLA_HEVC_GRID + x;
                int box = y == 3 && x == t, noise = !y;
                uint16_t v[3] = { noise ? 64 + rand() % 877 : box ? 940 : 64 + 87 * x,
                                  noise ? 64 + rand() % 897 : box ? 512 : 100 + 80 * x,
                                  noise ? 64 + rand() % 897 : box ? 512 : 900 - 80 * x };

                src.y[at] = v[0];
                src.c[0][at] = v[1];
                src.c[1][at] = v[2];
                fwrite(v, 2, 3, ref);
            }
        }
        n = imola_hevc_slice(&h, !t, order[t], t ? order[t - 1] : 0, &src, &rec, buf, cap);
        fwrite(buf, 1, n, es);
    }
    return 0;
}
"""

DECODER = r"""
import Foundation
import VideoToolbox
let a = CommandLine.arguments
let es = [UInt8](FileManager.default.contents(atPath: a[1])!), ref = [UInt8](FileManager.default.contents(atPath: a[2])!)
let w = Int(a[3])!, h = Int(a[4])!, chroma = Int(a[5])!, depth = Int(a[6])!
var units: [[UInt8]] = [], p = 0
while p + 4 <= es.count {
    let n = Int(es[p]) << 24 | Int(es[p+1]) << 16 | Int(es[p+2]) << 8 | Int(es[p+3])
    units.append(Array(es[p..<p+4+n])); p += 4 + n
}
var fmt: CMFormatDescription?
let sets = units.prefix(3).map { Array($0.dropFirst(4)) }
let ptrs = sets.map { s -> UnsafeMutablePointer<UInt8> in let m = UnsafeMutablePointer<UInt8>.allocate(capacity: s.count); m.initialize(from: s, count: s.count); return m }
var up = ptrs.map { UnsafePointer($0) }, sz = sets.map { $0.count }
precondition(CMVideoFormatDescriptionCreateFromHEVCParameterSets(allocator: nil, parameterSetCount: 3, parameterSetPointers: &up, parameterSetSizes: &sz, nalUnitHeaderLength: 4, extensions: nil, formatDescriptionOut: &fmt) == 0)
let pf: OSType = chroma == 2 ? (depth == 10 ? kCVPixelFormatType_422YpCbCr10BiPlanarVideoRange : kCVPixelFormatType_422YpCbCr8BiPlanarVideoRange)
    : (depth == 10 ? kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange)
var s: VTDecompressionSession?
precondition(VTDecompressionSessionCreate(allocator: nil, formatDescription: fmt!, decoderSpecification: nil, imageBufferAttributes: [kCVPixelBufferPixelFormatTypeKey: pf] as CFDictionary, outputCallback: nil, decompressionSessionOut: &s) == 0)
let bw = (w + 31) / 32, bh = (h + 31) / 32
var worst = 0, decoded = 0
for (i, u) in units.dropFirst(3).enumerated() {
    var block: CMBlockBuffer?, sample: CMSampleBuffer?, size = u.count
    CMBlockBufferCreateWithMemoryBlock(allocator: nil, memoryBlock: nil, blockLength: u.count, blockAllocator: nil, customBlockSource: nil, offsetToData: 0, dataLength: u.count, flags: 1, blockBufferOut: &block)
    CMBlockBufferReplaceDataBytes(with: u, blockBuffer: block!, offsetIntoDestination: 0, dataLength: u.count)
    CMSampleBufferCreateReady(allocator: nil, dataBuffer: block, formatDescription: fmt, sampleCount: 1, sampleTimingEntryCount: 0, sampleTimingArray: nil, sampleSizeEntryCount: 1, sampleSizeArray: &size, sampleBufferOut: &sample)
    let st = VTDecompressionSessionDecodeFrame(s!, sampleBuffer: sample!, flags: [], infoFlagsOut: nil) { status, _, image, _, _ in
        guard status == 0, let img = image else { return }
        decoded += 1
        CVPixelBufferLockBaseAddress(img, .readOnly)
        func at(_ plane: Int, _ x: Int, _ y: Int) -> Int {
            let row = CVPixelBufferGetBaseAddressOfPlane(img, plane)! + y * CVPixelBufferGetBytesPerRowOfPlane(img, plane)
            return depth == 10 ? Int(row.load(fromByteOffset: 2 * x, as: UInt16.self) >> 6) : Int(row.load(fromByteOffset: x, as: UInt8.self))
        }
        for by in 0..<bh { for bx in 0..<bw {
            let o = (i * bw * bh + by * bw + bx) * 6
            func want(_ k: Int) -> Int { Int(ref[o + 2*k]) | Int(ref[o + 2*k + 1]) << 8 }
            let lx = min(32 * bx + 17, w - 1), ly = min(32 * by + 15, h - 1)
            worst = max(worst, abs(at(0, lx, ly) - want(0)))
            let cy = chroma == 2 ? [min(32 * by + 7, h - 1), min(32 * by + 23, h - 1)] : [min(16 * by + 7, h / 2 - 1)]
            for y in cy { for k in 0..<2 { worst = max(worst, abs(at(1, 2 * (lx / 2) + k, y) - want(1 + k))) } }
        } }
        CVPixelBufferUnlockBaseAddress(img, .readOnly)
    }
    if st != 0 { print("decode error", st, "unit", i); exit(1) }
    VTDecompressionSessionWaitForAsynchronousFrames(s!)
}
print(decoded, units.count - 3, worst)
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
                cus = 4 * ((args[0] + 63) // 64) * ((args[1] + 63) // 64)
                self.assertLess(len(units[3]), cus // 2)    # a grey 32x32 CU: the two mode bits and little else
                self.assertLess(len(units[4]), 100)

    @unittest.skipUnless(shutil.which("cc") and shutil.which("swiftc"), "needs a C compiler and VideoToolbox")
    def test_hevc_pictures_decode_to_the_source(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "g.c").write_text(PICTURE_HARNESS)
            (d / "dec.swift").write_text(DECODER)
            subprocess.run(["cc", "-O2", "-I", str(HEADER_DIR), "-o", str(d / "g"), str(d / "g.c")], check=True)
            subprocess.run(["swiftc", "-suppress-warnings", "-o", str(d / "dec"), str(d / "dec.swift")], check=True)
            subprocess.run(["./g"], cwd=d, check=True)
            out = subprocess.run(["./dec", "es", "ref", "320", "192", "2", "10"], cwd=d, check=True,
                                 capture_output=True, text=True).stdout.split()
            decoded, units, worst = map(int, out)
            self.assertEqual((decoded, units), (6, 6))
            self.assertLessEqual(worst, 8)      # 2 steps of 8 bit: the change threshold


if __name__ == "__main__":
    unittest.main()
