// scene-webcam: the Mac's default webcam as the scene of the simulated ILCE-6700 sensor (cp-scene-file).
//
// usage: scene-webcam FILE
//
// Writes each camera picture, centre-cropped to 3:2 and scaled to the sensor picture of the model, to the
// memory-mapped FILE (format: hw/arm/sony-a6700-cp.c, cp-scene-file): a 64-byte header, then BUFFERS pictures of
// 8-bit linear-light R, G, B. Buffer (seq + 1) % BUFFERS is filled first and seq + 1 published after it, so a
// reader never takes a half-written picture. Camera pixels are gamma coded (sRGB curve [A]) and the scene is linear
// light: the conversion is here, once.
//
// The launcher (prism-research tools.research.a6700 power-on --scene webcam) compiles and starts it. It ends when
// its parent does. Exit status: 2 access denied, 3 no camera, 1 anything else.

import AVFoundation
import Accelerate
import Foundation

let width = 2072, height = 1382     // CP_SCENE_W x CP_SCENE_H: the model then does no scaling of its own
let buffers = 3, head = 64
let pictureBytes = width * height * 3

func die(_ status: Int32, _ why: String) -> Never {
    FileHandle.standardError.write(Data("scene-webcam: \(why)\n".utf8))
    exit(status)
}

final class Writer: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    private let map: UnsafeMutableRawPointer
    private let scaled = UnsafeMutablePointer<UInt8>.allocate(capacity: width * height * 4)
    private let linear: [UInt8]
    private var seq: UInt64 = 0

    init(path: String) {
        let size = head + buffers * pictureBytes
        let fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0o600)
        guard fd >= 0, ftruncate(fd, off_t(size)) == 0,
              let base = mmap(nil, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0), base != MAP_FAILED else {
            die(1, "cannot create \(path): \(String(cString: strerror(errno)))")
        }
        close(fd)
        map = base
        linear = (0..<256).map { v in
            let s = Double(v) / 255
            let l = s <= 0.04045 ? s / 12.92 : pow((s + 0.055) / 1.055, 2.4)
            return UInt8((l * 255).rounded())
        }
        super.init()
        map.copyMemory(from: "A6SCENE1", byteCount: 8)
        map.storeBytes(of: UInt32(width), toByteOffset: 8, as: UInt32.self)
        map.storeBytes(of: UInt32(height), toByteOffset: 12, as: UInt32.self)
        map.storeBytes(of: UInt32(buffers), toByteOffset: 16, as: UInt32.self)
    }

    func captureOutput(_ output: AVCaptureOutput, didOutput sample: CMSampleBuffer,
                       from connection: AVCaptureConnection) {
        guard let image = CMSampleBufferGetImageBuffer(sample) else { return }
        CVPixelBufferLockBaseAddress(image, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(image, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(image) else { return }
        let w = CVPixelBufferGetWidth(image), h = CVPixelBufferGetHeight(image)
        let rowBytes = CVPixelBufferGetBytesPerRow(image)
        let cw = min(w, h * 3 / 2), ch = min(h, w * 2 / 3)      // the largest centred 3:2 part
        var src = vImage_Buffer(data: base + (h - ch) / 2 * rowBytes + (w - cw) / 2 * 4,
                                height: vImagePixelCount(ch), width: vImagePixelCount(cw), rowBytes: rowBytes)
        var dst = vImage_Buffer(data: scaled, height: vImagePixelCount(height), width: vImagePixelCount(width),
                                rowBytes: width * 4)
        guard vImageScale_ARGB8888(&src, &dst, nil, vImage_Flags(kvImageNoFlags)) == kvImageNoError else { return }
        let next = seq + 1
        let out = (map + head + Int(next % UInt64(buffers)) * pictureBytes).assumingMemoryBound(to: UInt8.self)
        linear.withUnsafeBufferPointer { lut in
            for i in 0..<(width * height) {     // BGRA in, RGB out
                out[3 * i] = lut[Int(scaled[4 * i + 2])]
                out[3 * i + 1] = lut[Int(scaled[4 * i + 1])]
                out[3 * i + 2] = lut[Int(scaled[4 * i])]
            }
        }
        OSMemoryBarrier()                       // the picture before its number
        map.storeBytes(of: next, toByteOffset: 24, as: UInt64.self)
        seq = next
    }
}

guard CommandLine.arguments.count == 2 else { die(1, "usage: scene-webcam FILE") }

switch AVCaptureDevice.authorizationStatus(for: .video) {
case .authorized:
    break
case .notDetermined:
    let answered = DispatchSemaphore(value: 0)
    var granted = false
    AVCaptureDevice.requestAccess(for: .video) { granted = $0; answered.signal() }
    answered.wait()
    if !granted { die(2, "camera access was refused") }
default:
    die(2, "camera access is denied for this terminal")
}
guard let device = AVCaptureDevice.default(for: .video) else { die(3, "no camera found") }

let session = AVCaptureSession()
session.sessionPreset = .high
let output = AVCaptureVideoDataOutput()
output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA]
output.alwaysDiscardsLateVideoFrames = true
do {
    let input = try AVCaptureDeviceInput(device: device)
    guard session.canAddInput(input), session.canAddOutput(output) else { die(1, "cannot use \(device.localizedName)") }
    session.addInput(input)
    session.addOutput(output)
} catch {
    die(1, "cannot open \(device.localizedName): \(error.localizedDescription)")
}
let writer = Writer(path: CommandLine.arguments[1])
output.setSampleBufferDelegate(writer, queue: DispatchQueue(label: "scene-webcam"))

let parent = getppid()
let watch = DispatchSource.makeTimerSource()
watch.schedule(deadline: .now() + 1, repeating: 1.0)
watch.setEventHandler { if getppid() != parent { exit(0) } }
watch.resume()

session.startRunning()
dispatchMain()
