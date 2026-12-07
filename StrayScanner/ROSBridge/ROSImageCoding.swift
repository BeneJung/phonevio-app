//
//  ROSImageCoding.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  Images in and out through ImageIO and Core Graphics: reading a picture file, getting its
//  8-bit grey pixels (for sensor_msgs/Image mono8) and encoding JPEG (for
//  sensor_msgs/CompressedImage). New code.
//

import CoreGraphics
import Foundation
import ImageIO

enum ROSImageCoding {
    /// The first image of a file (PNG, JPEG, ...).
    static func load(_ url: URL) -> CGImage? {
        guard let src = CGImageSourceCreateWithURL(url as CFURL, nil) else { return nil }
        return CGImageSourceCreateImageAtIndex(src, 0, nil)
    }

    /// Whether the image has one colour channel (grey).
    static func isGray(_ image: CGImage) -> Bool {
        image.colorSpace?.model == .monochrome
    }

    /// 8-bit grey pixels, rows packed. An 8-bit grey image gives its stored values unchanged;
    /// anything else is drawn into a grey context (Core Graphics converts the colours).
    static func grayPixels(_ image: CGImage) -> [UInt8]? {
        let w = image.width, h = image.height
        if isGray(image), image.bitsPerComponent == 8, image.bitsPerPixel == 8, image.alphaInfo == .none,
           let cf = image.dataProvider?.data, CFDataGetLength(cf) >= image.bytesPerRow * (h - 1) + w {
            let src = cf as Data
            var px = [UInt8](repeating: 0, count: w * h)
            src.withUnsafeBytes { s in
                for y in 0..<h {
                    for x in 0..<w { px[y * w + x] = s[y * image.bytesPerRow + x] }
                }
            }
            return px
        }
        var px = [UInt8](repeating: 0, count: w * h)
        let ok = px.withUnsafeMutableBytes { raw -> Bool in
            guard let ctx = CGContext(data: raw.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                      space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)
            else { return false }
            ctx.interpolationQuality = .none
            ctx.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
            return true
        }
        return ok ? px : nil
    }

    /// A grey CGImage from packed 8-bit pixels.
    static func grayImage(width: Int, height: Int, pixels: [UInt8]) -> CGImage? {
        precondition(pixels.count == width * height)
        guard let provider = CGDataProvider(data: Data(pixels) as CFData) else { return nil }
        return CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: width,
                       space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.none.rawValue),
                       provider: provider, decode: nil, shouldInterpolate: false, intent: .defaultIntent)
    }

    /// JPEG bytes; `quality` 0...1.
    static func jpeg(_ image: CGImage, quality: Double = 0.9) -> Data? {
        let out = NSMutableData()
        guard let dest = CGImageDestinationCreateWithData(out as CFMutableData, "public.jpeg" as CFString, 1, nil) else { return nil }
        CGImageDestinationAddImage(dest, image, [kCGImageDestinationLossyCompressionQuality: quality] as CFDictionary)
        guard CGImageDestinationFinalize(dest) else { return nil }
        return out as Data
    }

    /// The CompressedImage `format` string image_transport writes for a JPEG of this image.
    static func jpegFormat(gray: Bool) -> String {
        gray ? "mono8; jpeg compressed mono8" : "bgr8; jpeg compressed bgr8"
    }
}
