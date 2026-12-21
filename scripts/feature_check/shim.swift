//
//  A stand-in for the parts of XCTest the feature tests use, so that they run on the Mac as a
//  plain program (scripts/feature_check). A failed check is printed and counted.
//
import Foundation

var failures = 0

class XCTestCase {
    required init() {}
}

func fail(_ what: String, _ message: String, _ file: StaticString, _ line: UInt) {
    failures += 1
    print("FAILED \(file):\(line): \(what) \(message)")
}
func XCTAssertTrue(_ v: Bool, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if !v { fail("not true", message, file, line) } }
func XCTAssertFalse(_ v: Bool, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if v { fail("not false", message, file, line) } }
func XCTAssertNil<T>(_ v: T?, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if v != nil { fail("not nil", message, file, line) } }
func XCTAssertEqual<T: Equatable>(_ a: T, _ b: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) {
    if a != b { fail("\(a) != \(b)", message, file, line) }
}
func XCTAssertEqual<T: FloatingPoint>(_ a: T, _ b: T, accuracy: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) {
    if abs(a - b) > accuracy { fail("\(a) != \(b) +- \(accuracy)", message, file, line) }
}
func XCTAssertLessThan<T: Comparable>(_ a: T, _ b: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if !(a < b) { fail("\(a) !< \(b)", message, file, line) } }
func XCTAssertLessThanOrEqual<T: Comparable>(_ a: T, _ b: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if !(a <= b) { fail("\(a) !<= \(b)", message, file, line) } }
func XCTAssertGreaterThan<T: Comparable>(_ a: T, _ b: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if !(a > b) { fail("\(a) !> \(b)", message, file, line) } }
func XCTAssertGreaterThanOrEqual<T: Comparable>(_ a: T, _ b: T, _ message: String = "", file: StaticString = #file, line: UInt = #line) { if !(a >= b) { fail("\(a) !>= \(b)", message, file, line) } }
func XCTFail(_ message: String = "", file: StaticString = #file, line: UInt = #line) { fail("failed", message, file, line) }
