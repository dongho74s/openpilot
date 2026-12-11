// Renders the SF Symbols pretty mode uses into one white atlas (web/assets/pretty/icons.png + icons.json).
// Run on a Mac: swift export_pretty_icons.swift <out dir>
// Monochrome rendering recoloured white with source-atop, so the symbol keeps its own cut-outs; the page tints it.
import AppKit

let names = [
  "steeringwheel", "gauge.with.dots.needle.67percent", "thermometer.medium", "music.note",
  "exclamationmark.triangle.fill", "info.circle.fill",
  "arrow.turn.up.left", "arrow.turn.up.right", "arrow.up.left", "arrow.up.right", "arrow.up",
  "arrow.uturn.left", "arrow.trianglehead.counterclockwise", "flag.checkered",
  // the vehicle card's readings (ClusterHudVehicleSlot items)
  "fuelpump.fill", "oilcan.fill", "minus.plus.batteryblock.fill", "thermometer.variable", "wind", "bolt.car.fill",
  "thermometer.sun.fill", "gauge.with.needle.fill", "gauge.with.dots.needle.100percent", "arrow.up.forward",
  "exclamationmark.brakesignal",
  "car.fill", "waveform", "pause.fill",
  // turn signals and hazards: the cluster's own tell-tale arrows and the hazard switch symbol
  "arrowshape.left.fill", "arrowshape.right.fill", "hazardsign.fill",
]
let cell = 96, pad = 6, cols = 6
let rows = (names.count + cols - 1) / cols
let out = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "."
let rep = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: cols * cell, pixelsHigh: rows * cell, bitsPerSample: 8,
                           samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB, bytesPerRow: 0, bitsPerPixel: 0)!
rep.size = NSSize(width: cols * cell, height: rows * cell)
NSGraphicsContext.saveGraphicsState()
NSGraphicsContext.current = NSGraphicsContext(bitmapImageRep: rep)
var meta: [String: [Int]] = [:]
for (i, name) in names.enumerated() {
  guard let base = NSImage(systemSymbolName: name, accessibilityDescription: nil),
        let img = base.withSymbolConfiguration(NSImage.SymbolConfiguration(pointSize: CGFloat(cell) * 0.7, weight: .semibold)) else {
    FileHandle.standardError.write("missing \(name)\n".data(using: .utf8)!); exit(1)
  }
  let col = i % cols, row = i / cols
  let inner = CGFloat(cell - 2 * pad), s = img.size, k = min(inner / s.width, inner / s.height)
  let w = s.width * k, h = s.height * k
  // AppKit's origin is bottom-left; the atlas is read top-down
  let x = CGFloat(col * cell) + (CGFloat(cell) - w) / 2
  let y = CGFloat((rows - 1 - row) * cell) + (CGFloat(cell) - h) / 2
  let r = NSRect(x: x, y: y, width: w, height: h)
  img.draw(in: r)
  NSColor.white.setFill()
  r.fill(using: .sourceAtop)
  meta[name] = [col * cell, row * cell]
}
NSGraphicsContext.restoreGraphicsState()
try! rep.representation(using: .png, properties: [:])!.write(to: URL(fileURLWithPath: "\(out)/icons.png"))
let json: [String: Any] = ["image": "icons.png", "cell": cell, "icons": meta]
try! JSONSerialization.data(withJSONObject: json, options: [.prettyPrinted, .sortedKeys]).write(to: URL(fileURLWithPath: "\(out)/icons.json"))
print("ok \(names.count) icons, \(cols * cell)x\(rows * cell)")
