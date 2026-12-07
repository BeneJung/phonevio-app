//
//  StrayScannerTests.swift
//  StrayScannerTests
//
//  Created by Kenneth Blomqvist on 2/27/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import XCTest
import ImageIO
@testable import PhoneVIO

class StrayScannerTests: XCTestCase {

    override func setUpWithError() throws {
        // Put setup code here. This method is called before the invocation of each test method in the class.
    }

    override func tearDownWithError() throws {
        // Put teardown code here. This method is called after the invocation of each test method in the class.
    }

    // The depth maps are written as 16-bit grey PNG in millimetres (Helpers/DepthEncoder.swift); this
    // replaces the test of the old .npy writer (NPYArrayWrapper), which the app no longer has.
    func testDepthPNGRoundTrip() throws {
        let width = 50, height = 25, rowLength = 52
        var metres = [Float32](repeating: 0, count: rowLength * height)
        for y in 0..<height { for x in 0..<width { metres[y * rowLength + x] = Float32(y * width + x) * 0.001 } }
        metres[1] = -1; metres[2] = .nan; metres[3] = 70
        let png = try XCTUnwrap(metres.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: width, height: height, rowLength: rowLength) })

        let source = try XCTUnwrap(CGImageSourceCreateWithData(png as CFData, nil))
        let image = try XCTUnwrap(CGImageSourceCreateImageAtIndex(source, 0, nil))
        XCTAssertEqual(image.width, width)
        XCTAssertEqual(image.height, height)
        XCTAssertEqual(image.bitsPerComponent, 16)
        let data = try XCTUnwrap(image.dataProvider?.data as Data?)
        func value(_ x: Int, _ y: Int) -> UInt16 {
            let o = y * image.bytesPerRow + x * 2
            let big = image.bitmapInfo.contains(.byteOrder16Little) == false
            return big ? UInt16(data[o]) << 8 | UInt16(data[o + 1]) : UInt16(data[o + 1]) << 8 | UInt16(data[o])
        }
        XCTAssertEqual(value(0, 0), 0)
        XCTAssertEqual(value(1, 0), 0)          // negative
        XCTAssertEqual(value(2, 0), 0)          // NaN
        XCTAssertEqual(value(3, 0), 65535)      // 70 m, clamped
        XCTAssertEqual(value(4, 0), 4)
        XCTAssertEqual(value(width - 1, height - 1), UInt16(width * height - 1))
    }

}
