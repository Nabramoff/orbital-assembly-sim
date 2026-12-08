// Builds the Earth textures for Orbital Assembly from NASA imagery (macOS: CoreGraphics and ImageIO).
//
//   swiftc -O -swift-version 5 scripts/earthtool.swift -o earthtool
//   earthtool reencode <in> <out.avif|.jpg|.png> <quality 0..1>
//   earthtool detail <A1.jpg> <B1.jpg> <globe> <outdir>
//
// Sources, all public domain:
//   The globe: Blue Marble "Land ocean ice cloud" (8192 x 4096),
//     https://upload.wikimedia.org/wikipedia/commons/6/6b/Land_ocean_ice_cloud_hires.jpg
//     earthtool reencode Land_ocean_ice_cloud_hires.jpg public/textures/earth_8k.avif 0.5
//   The detail: Blue Marble Next Generation, July 2004, 500 m tiles A1 (180° W to 90° W) and B1
//     (90° W to 0°), both 90° N to the equator, from
//     https://assets.science.nasa.gov/content/dam/science/esd/eo/images/bmng/bmng-base/july/world.200407.3x21600x21600.A1.jpg (and B1)
//     earthtool detail A1.jpg B1.jpg public/textures/earth_8k.avif out
//   then copy out/earth_track.jpg to public/textures/, and the numbers in out/earth_track.json to
//   the earthDetail option in src/main.ts.
//
// "detail" writes a strip of fine detail along the start of the orbit's ground track. For each texel:
// log2 of how much brighter or darker the 500 m Blue Marble Next Generation (July 2004) is there than
// the same imagery at the resolution of the game's 8K globe (cubic B-spline, as the shader samples
// it), so the game can multiply the globe by it. Where the globe shows cloud (much brighter than the
// cloud-free BMNG), the detail fades out. Also writes preview crops and earth_track.json.
//
//   earthtool crop <in> <out.png> <x> <y> <w> <h> <scale>   (a crop with square pixels, to look at)

import CoreGraphics
import Foundation
import ImageIO
import UniformTypeIdentifiers

func fail(_ message: String) -> Never {
  FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
  exit(1)
}

func loadImage(_ path: String) -> CGImage {
  let url = URL(fileURLWithPath: path) as CFURL
  guard let source = CGImageSourceCreateWithURL(url, nil),
    let image = CGImageSourceCreateImageAtIndex(source, 0, [kCGImageSourceShouldCache: false] as CFDictionary)
  else { fail("Can't read \(path)") }
  return image
}

func writeImage(_ image: CGImage, _ path: String, quality: Double) {
  let type = path.hasSuffix(".avif") ? "public.avif" : path.hasSuffix(".png") ? UTType.png.identifier : UTType.jpeg.identifier
  guard let dest = CGImageDestinationCreateWithURL(URL(fileURLWithPath: path) as CFURL, type as CFString, 1, nil) else {
    fail("Can't write \(path)")
  }
  CGImageDestinationAddImage(dest, image, [kCGImageDestinationLossyCompressionQuality: quality] as CFDictionary)
  if !CGImageDestinationFinalize(dest) { fail("Couldn't finish \(path)") }
}

/// 8-bit grey (gamma 2.2), row 0 at the top.
struct Gray {
  let w: Int
  let h: Int
  let px: UnsafeMutablePointer<UInt8>
}

func loadGray(_ path: String) -> Gray {
  let image = loadImage(path)
  let w = image.width, h = image.height
  let px = UnsafeMutablePointer<UInt8>.allocate(capacity: w * h)
  guard let ctx = CGContext(data: px, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
    space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue)
  else { fail("No grey context for \(path)") }
  ctx.interpolationQuality = .none
  ctx.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
  return Gray(w: w, h: h, px: px)
}

/// 8-bit RGBX, row 0 at the top.
struct RGB {
  let w: Int
  let h: Int
  let px: UnsafeMutablePointer<UInt8>
}

func loadRGB(_ path: String) -> RGB {
  let image = loadImage(path)
  let w = image.width, h = image.height
  let px = UnsafeMutablePointer<UInt8>.allocate(capacity: w * h * 4)
  guard let ctx = CGContext(data: px, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
    space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)
  else { fail("No RGB context for \(path)") }
  ctx.interpolationQuality = .none
  ctx.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
  return RGB(w: w, h: h, px: px)
}

func grayImage(_ px: UnsafeMutablePointer<UInt8>, _ w: Int, _ h: Int) -> CGImage {
  let ctx = CGContext(data: px, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
    space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)!
  return ctx.makeImage()!
}

func rgbImage(_ px: UnsafeMutablePointer<UInt8>, _ w: Int, _ h: Int) -> CGImage {
  let ctx = CGContext(data: px, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
    space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
  return ctx.makeImage()!
}

// Gamma 2.2 to linear, and sRGB to linear.
let toLinear: [Float] = (0..<256).map { powf(Float($0) / 255, 2.2) }
let srgbToLinear: [Float] = (0..<256).map {
  let c = Float($0) / 255
  return c <= 0.04045 ? c / 12.92 : powf((c + 0.055) / 1.055, 2.4)
}
func linearToSrgb8(_ v: Float) -> UInt8 {
  let c = max(0, min(1, v))
  let s = c <= 0.0031308 ? c * 12.92 : 1.055 * powf(c, 1 / 2.4) - 0.055
  return UInt8(max(0, min(255, (s * 255).rounded())))
}

func smoothstep(_ a: Float, _ b: Float, _ x: Float) -> Float {
  let t = max(0, min(1, (x - a) / (b - a)))
  return t * t * (3 - 2 * t)
}

let args = CommandLine.arguments
guard args.count >= 2 else { fail("usage: earthtool reencode|detail ...") }

if args[1] == "reencode" {
  guard args.count == 5, let q = Double(args[4]) else { fail("usage: earthtool reencode in out quality") }
  writeImage(loadImage(args[2]), args[3], quality: q)
  exit(0)
}

// earthtool crop <in> <out.png> <x> <y> <w> <h> <scale>: a crop blown up with square pixels, to look at.
if args[1] == "crop" {
  guard args.count == 9, let x = Int(args[4]), let y = Int(args[5]), let w = Int(args[6]), let h = Int(args[7]),
    let s = Int(args[8]), let crop = loadImage(args[2]).cropping(to: CGRect(x: x, y: y, width: w, height: h))
  else { fail("usage: earthtool crop in out x y w h scale") }
  let ctx = CGContext(data: nil, width: w * s, height: h * s, bitsPerComponent: 8, bytesPerRow: 0,
    space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
  ctx.interpolationQuality = .none
  ctx.draw(crop, in: CGRect(x: 0, y: 0, width: w * s, height: h * s))
  writeImage(ctx.makeImage()!, args[3], quality: 1)
  exit(0)
}

guard args[1] == "detail", args.count == 6 else { fail("usage: earthtool detail A1 B1 base outdir") }
let outDir = args[5]
let deg = Float.pi / 180

// ---- The orbit (src/sim/orbit.ts LEO_400): 51.6°, ascending through 25° N, 85° W.
let inclination: Float = 51.6 * deg
let startLat: Float = 25 * deg
let startLon: Float = -85 * deg
let u0 = asinf(min(1, sinf(startLat) / sinf(inclination)))
let node = startLon - atan2f(cosf(inclination) * sinf(u0), cosf(u0))
// Ascending node, 90° on along the orbit, and the orbit normal, in Earth axes (z north, x at 0° lon).
let A: (Float, Float, Float) = (cosf(node), sinf(node), 0)
let B: (Float, Float, Float) = (-cosf(inclination) * sinf(node), cosf(inclination) * cosf(node), sinf(inclination))
let H: (Float, Float, Float) = (A.1 * B.2 - A.2 * B.1, A.2 * B.0 - A.0 * B.2, A.0 * B.1 - A.1 * B.0)

// ---- The strip: from 6° behind the start to 42° ahead (about 10 minutes), 8° either side.
let uStart = u0 - 6 * deg, uEnd = u0 + 42 * deg
let cStart: Float = -8 * deg, cEnd: Float = 8 * deg
let kmPerRad: Float = 6371
let texelKm: Float = 0.75
let W = Int(((uEnd - uStart) * kmPerRad / texelKm).rounded())
let Hh = Int(((cEnd - cStart) * kmPerRad / texelKm).rounded())
let du = (uEnd - uStart) / Float(W), dc = (cEnd - cStart) / Float(Hh)
print("strip \(W) x \(Hh), u \(uStart / deg)…\(uEnd / deg)°, node \(node / deg)°")

// ---- Sources. BMNG tiles: A1 covers 180° W to 90° W, B1 90° W to 0°, both 90° N to the equator.
print("loading tiles…")
let tiles = [loadGray(args[2]), loadGray(args[3])]
for t in tiles where t.w != 21600 || t.h != 21600 { fail("Tiles must be 21600 x 21600") }
let base = loadRGB(args[4])
guard base.w == 8192, base.h == 4096 else { fail("Base must be 8192 x 4096") }

// The globe's resolution: BMNG averaged (in linear light) onto the 8K grid, for 180° W to 0°, 90° N to 0°.
let gridW = 4096, gridH = 2048
var lo = [Float](repeating: 0, count: gridW * gridH)
do {
  var count = [Float](repeating: 0, count: gridW * gridH)
  for (k, t) in tiles.enumerated() {
    for y in 0..<t.h {
      let gy = y * gridH / t.h
      let row = t.px + y * t.w
      for x in 0..<t.w {
        let gx = k * 2048 + x * 2048 / t.w
        lo[gy * gridW + gx] += toLinear[Int(row[x])]
        count[gy * gridW + gx] += 1
      }
    }
  }
  for i in 0..<lo.count { lo[i] /= max(count[i], 1) }
}
print("averaged")

/// Bilinear sample of the BMNG tiles (linear light) at a latitude and longitude (radians).
func fine(_ lat: Float, _ lon: Float) -> Float {
  let lonDeg = lon / deg, latDeg = lat / deg
  let k = lonDeg < -90 ? 0 : 1
  let t = tiles[k]
  let x = (lonDeg - (k == 0 ? -180 : -90)) / 90 * 21600 - 0.5
  let y = (90 - latDeg) / 90 * 21600 - 0.5
  let x0 = max(0, min(t.w - 2, Int(floorf(x)))), y0 = max(0, min(t.h - 2, Int(floorf(y))))
  let fx = max(0, min(1, x - Float(x0))), fy = max(0, min(1, y - Float(y0)))
  let p = t.px + y0 * t.w + x0
  let a = toLinear[Int(p[0])], b = toLinear[Int(p[1])], c = toLinear[Int(p[t.w])], d = toLinear[Int(p[t.w + 1])]
  return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy
}

/// Cubic B-spline samples on the 8K grid, the filter the game's shader uses on the globe: of the
/// averaged BMNG, and of the globe itself (linear RGB).
@Sendable func bspline(_ f: Float) -> [Float] {
  let f2 = f * f, f3 = f2 * f
  return [(1 - 3 * f + 3 * f2 - f3) / 6, (4 - 6 * f2 + 3 * f3) / 6, (1 + 3 * f + 3 * f2 - 3 * f3) / 6, f3 / 6]
}
@Sendable func gridTaps(_ lat: Float, _ lon: Float) -> (xs: [Int], ys: [Int], wx: [Float], wy: [Float]) {
  let x = (lon / deg + 180) / 360 * 8192 - 0.5
  let y = (90 - lat / deg) / 180 * 4096 - 0.5
  let xi = Int(floorf(x)), yi = Int(floorf(y))
  let xs = (-1...2).map { max(0, min(gridW - 1, xi + $0)) }, ys = (-1...2).map { max(0, min(gridH - 1, yi + $0)) }
  return (xs, ys, bspline(x - Float(xi)), bspline(y - Float(yi)))
}
func coarse(_ lat: Float, _ lon: Float) -> Float {
  let t = gridTaps(lat, lon)
  var sum: Float = 0
  for j in 0..<4 { for i in 0..<4 { sum += t.wx[i] * t.wy[j] * lo[t.ys[j] * gridW + t.xs[i]] } }
  return sum
}
func globe(_ lat: Float, _ lon: Float) -> (Float, Float, Float) {
  let t = gridTaps(lat, lon)
  var r: Float = 0, g: Float = 0, b: Float = 0
  for j in 0..<4 {
    for i in 0..<4 {
      let w = t.wx[i] * t.wy[j], o = (t.ys[j] * base.w + t.xs[i]) * 4
      r += w * srgbToLinear[Int(base.px[o])]; g += w * srgbToLinear[Int(base.px[o + 1])]; b += w * srgbToLinear[Int(base.px[o + 2])]
    }
  }
  return (r, g, b)
}

/// Latitude and longitude of a point on the strip: u along the orbit, c across it (radians).
func latLon(_ u: Float, _ c: Float) -> (Float, Float) {
  let cu = cosf(u) * cosf(c), su = sinf(u) * cosf(c), sc = sinf(c)
  let x = cu * A.0 + su * B.0 + sc * H.0
  let y = cu * A.1 + su * B.1 + sc * H.1
  let z = cu * A.2 + su * B.2 + sc * H.2
  return (asinf(max(-1, min(1, z))), atan2f(y, x))
}

// ---- The detail: log2(fine / coarse), faded under cloud, stored as 128 + 127 · v / RANGE.
let RANGE: Float = 1.5
let EPS: Float = 0.004
let strip = UnsafeMutablePointer<UInt8>.allocate(capacity: W * Hh)
let cloudOut = UnsafeMutablePointer<UInt8>.allocate(capacity: W * Hh)
let taps: [(Float, Float)] = [(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)]
DispatchQueue.concurrentPerform(iterations: Hh) { row in
  let c = cEnd - (Float(row) + 0.5) * dc
  for col in 0..<W {
    let u = uStart + (Float(col) + 0.5) * du
    var hi: Float = 0
    for (su, sc) in taps {
      let (lat, lon) = latLon(u + su * du, c + sc * dc)
      hi += fine(lat, lon)
    }
    hi *= 0.25
    let (lat, lon) = latLon(u, c)
    let low = coarse(lat, lon)
    let g = globe(lat, lon)
    let globeLum = 0.2126 * g.0 + 0.7152 * g.1 + 0.0722 * g.2
    // Relative detail, so it survives the two images' different brightness; thin haze keeps it, and it
    // fades out under real cloud (much brighter than the cloud-free BMNG).
    let cloud = smoothstep(0.1, 0.35, globeLum - low)
    let v = log2f((hi + EPS) / (low + EPS)) * (1 - cloud)
    strip[row * W + col] = UInt8(max(0, min(255, (128 + 127 * v / RANGE).rounded())))
    cloudOut[row * W + col] = UInt8((cloud * 255).rounded())
  }
}
print("strip done")

writeImage(grayImage(strip, W, Hh), outDir + "/earth_track.jpg", quality: 0.82)
writeImage(grayImage(cloudOut, W, Hh), outDir + "/preview_cloud.jpg", quality: 0.8)

// ---- Previews in strip space: the globe as it is, and with the detail (decoded back from the JPEG).
let decoded = loadGray(outDir + "/earth_track.jpg")
let pw = 1400, ph = 900
let px0 = Int(Float(W) * 0.08), py0 = (Hh - ph) / 2  // near the start: Florida and the Gulf
let before = UnsafeMutablePointer<UInt8>.allocate(capacity: pw * ph * 4)
let after = UnsafeMutablePointer<UInt8>.allocate(capacity: pw * ph * 4)
for y in 0..<ph {
  for x in 0..<pw {
    let col = px0 + x, row = py0 + y
    let u = uStart + (Float(col) + 0.5) * du, c = cEnd - (Float(row) + 0.5) * dc
    let (lat, lon) = latLon(u, c)
    let g = globe(lat, lon)
    let v = (Float(decoded.px[row * W + col]) - 128) / 127 * RANGE
    let m = powf(2, v)
    let o = (y * pw + x) * 4
    before[o] = linearToSrgb8(g.0); before[o + 1] = linearToSrgb8(g.1); before[o + 2] = linearToSrgb8(g.2)
    after[o] = linearToSrgb8(g.0 * m); after[o + 1] = linearToSrgb8(g.1 * m); after[o + 2] = linearToSrgb8(g.2 * m)
  }
}
writeImage(rgbImage(before, pw, ph), outDir + "/preview_before.jpg", quality: 0.9)
writeImage(rgbImage(after, pw, ph), outDir + "/preview_after.jpg", quality: 0.9)

let meta: [String: Any] = [
  "inclinationDeg": Double(inclination / deg), "nodeDeg": Double(node / deg),
  "uStartDeg": Double(uStart / deg), "uEndDeg": Double(uEnd / deg),
  "cStartDeg": Double(cStart / deg), "cEndDeg": Double(cEnd / deg),
  "range": Double(RANGE), "width": W, "height": Hh,
]
let json = try! JSONSerialization.data(withJSONObject: meta, options: [.prettyPrinted, .sortedKeys])
try! json.write(to: URL(fileURLWithPath: outDir + "/earth_track.json"))
print("wrote \(outDir)")
