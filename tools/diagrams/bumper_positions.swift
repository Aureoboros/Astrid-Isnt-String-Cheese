import AppKit
import Foundation

// Run from the repository root: swift tools/diagrams/bumper_positions.swift
let root = URL(fileURLWithPath: CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : FileManager.default.currentDirectoryPath)
struct DiagramTarget {
    let alliance: String; let name: String; let x: Double; let y: Double
    let heading: Double; let servo: Double
    var code: String {
        let prefix = alliance == "BLUE" ? "B" : "R"
        let suffix = ["Left bumper":"L", "Right bumper":"R", "Garden pickup":"G",
                      "Flower 1 pickup":"F1", "Flower 2 pickup":"F2", "Park":"P"][name]!
        return prefix + suffix
    }
}
let java = Process()
let javaHome = ProcessInfo.processInfo.environment["JAVA_HOME"]
let studioJava = "/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin/java"
let javaPath = javaHome.map { $0 + "/bin/java" }
    ?? (FileManager.default.fileExists(atPath: studioJava) ? studioJava : "/usr/bin/java")
java.executableURL = URL(fileURLWithPath: javaPath)
java.arguments = ["--class-path", root.appendingPathComponent("TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes").path,
                  root.appendingPathComponent("tools/diagrams/FieldDiagramData.java").path]
let pipe = Pipe(); java.standardOutput = pipe
try java.run()
let routeData = pipe.fileHandleForReading.readDataToEndOfFile()
java.waitUntilExit()
guard java.terminationStatus == 0 else { fatalError("Build TeamCode first, then regenerate the diagram") }
let targets = String(data: routeData, encoding: .utf8)!.split(separator: "\n").map { row -> DiagramTarget in
    let fields = row.split(separator: "|").map(String.init)
    guard fields.count == 6 else { fatalError("Unexpected route data") }
    return DiagramTarget(alliance: fields[0], name: fields[1], x: Double(fields[2])!,
                         y: Double(fields[3])!, heading: Double(fields[4])!, servo: Double(fields[5])!)
}
guard targets.count == 12 else { fatalError("Expected six targets for each alliance") }
let width = 1900, height = 1460
let bitmap = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: width, pixelsHigh: height, bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB, bytesPerRow: 0, bitsPerPixel: 0)!
NSGraphicsContext.saveGraphicsState()
NSGraphicsContext.current = NSGraphicsContext(bitmapImageRep: bitmap)
let blue = NSColor(calibratedRed: 0.1, green: 0.35, blue: 0.78, alpha: 1)
let red = NSColor(calibratedRed: 0.78, green: 0.16, blue: 0.2, alpha: 1)
let ink = NSColor(calibratedWhite: 0.13, alpha: 1)
let gray = NSColor(calibratedWhite: 0.65, alpha: 1)
func point(_ x: Double, _ y: Double) -> NSPoint { NSPoint(x: x, y: Double(height)-y) }
func line(_ x1: Double, _ y1: Double, _ x2: Double, _ y2: Double, _ color: NSColor, _ weight: Double = 2, _ dashed: Bool = false) {
    let path = NSBezierPath(); path.move(to: point(x1,y1)); path.line(to: point(x2,y2)); path.lineWidth = weight
    if dashed { let dash: [CGFloat] = [6,6]; path.setLineDash(dash, count: 2, phase: 0) }
    color.setStroke(); path.stroke()
}
func rectangle(_ x: Double, _ y: Double, _ w: Double, _ h: Double, _ color: NSColor) {
    color.setFill(); NSBezierPath(rect: NSRect(x: x, y: Double(height)-y-h, width: w, height: h)).fill()
}
func text(_ value: String, _ x: Double, _ y: Double, _ w: Double, _ h: Double, _ size: Double = 22, _ color: NSColor = ink, _ bold: Bool = false, _ center: Bool = false) {
    let style = NSMutableParagraphStyle(); style.alignment = center ? .center : .left
    let font = bold ? NSFont.boldSystemFont(ofSize: size) : NSFont.systemFont(ofSize: size)
    (value as NSString).draw(in: NSRect(x: x, y: Double(height)-y-h, width: w, height: h), withAttributes: [.font:font, .foregroundColor:color, .paragraphStyle:style])
}
func arrow(_ x1: Double, _ y1: Double, _ x2: Double, _ y2: Double, _ color: NSColor, _ weight: Double = 5) {
    line(x1,y1,x2,y2,color,weight)
    let angle = atan2(y2-y1,x2-x1)
    for offset in [-0.5,0.5] { line(x2,y2,x2-16*cos(angle+offset),y2-16*sin(angle+offset),color,weight) }
}
let cx = 950.0, cy = 714.0, scale = 7.0
func field(_ x: Double, _ y: Double) -> (Double,Double) { (cx+x*scale,cy-y*scale) }
rectangle(0,0,Double(width),Double(height),.white)
text("Bumper, pickup and parking positions",60,25,1780,60,38,ink,true,true)
text("Red / Blue targets • Left/right bumpers follow alliance players beside their garden",60,87,1780,42,23,ink,false,true)
text("Far wall  •  Y = +72",670,156,560,40,22,ink,false,true)
arrow(cx,210,cx,194,ink,3)
let border = NSBezierPath(rect: NSRect(x:cx-72*scale,y:Double(height)-(cy+72*scale),width:144*scale,height:144*scale))
border.lineWidth = 2; gray.setStroke(); border.stroke()
for tick in stride(from: -48.0, through: 48.0, by: 24.0) {
    let (x,y) = field(tick,tick)
    line(x,cy-72*scale,x,cy+72*scale,NSColor(calibratedWhite:0.94,alpha:1),1)
    line(cx-72*scale,y,cx+72*scale,y,NSColor(calibratedWhite:0.94,alpha:1),1)
}
line(cx,cy-72*scale,cx,cy+72*scale,gray,1,true)
line(cx-72*scale,cy,cx+72*scale,cy,gray,1)
arrow(cx+72*scale-35,cy,cx+72*scale,cy,ink,3)
text("+X",cx+72*scale+8,cy-15,65,35,20)
text("−X",cx-72*scale-65,cy-15,55,35,20)
text("Field center (0, 0)",cx+22,cy+9,280,35,20)
// TU06 Figures 9-2/9-5: red hive on -X, blue hive on +X.
// Hive silhouettes are schematic; the centered dashed rectangle is the nominal frame base.
let (frameX,frameY) = field(-49.46/2,38.95/2)
let frame = NSBezierPath(rect:NSRect(x:frameX,y:Double(height)-frameY-38.95*scale,width:49.46*scale,height:38.95*scale))
frame.lineWidth = 1.5
let frameDash: [CGFloat] = [5,5]; frame.setLineDash(frameDash,count:2,phase:0)
gray.setStroke(); frame.stroke()
for (x,color,label) in [(-12.0,red,"RED"),(12.0,blue,"BLUE")] {
    let (px,py) = field(x-10,18)
    rectangle(px,py,20*scale,36*scale,color.withAlphaComponent(0.10))
    text(label,px,py+27,20*scale,30,20,color,true,true)
    text("HIVE",px,py+62,20*scale,30,20,color,true,true)
    text("schematic",px,py+104,20*scale,25,15,color,false,true)
}
// Nominal tape regions from TU06 pp.65-67; use actual tape/seams for final placement.
for (x,y,color,label) in [(-72.0,48.0,red,"RED LOADING"),(61.0,-25.0,blue,"BLUE LOADING")] {
    let (px,py) = field(x,y)
    rectangle(px,py,11*scale,23*scale,color.withAlphaComponent(0.22))
    text(label,px-8,py-30,180,25,15,color,true)
}
for (x,y,color,label) in [(-72.0,-70.0,red,"RED GARDEN"),(49.0,72.0,blue,"BLUE GARDEN")] {
    let (px,py) = field(x,y)
    rectangle(px,py,23*scale,2*scale,color.withAlphaComponent(0.7))
    text(label,px,py+19,200,25,15,color,true)
}
let flowerColor=NSColor(calibratedRed:0.65,green:0.44,blue:0.05,alpha:1)
// Diamonds mark nominal wall/seam anchors, not flower centers or robot targets.
for (x,y) in [(-72.0,-24.0),(-24.0,72.0),(72.0,24.0),(24.0,-72.0)] {
    let (px,py)=field(x,y)
    let diamond=NSBezierPath(); diamond.move(to:point(px,py-9))
    diamond.line(to:point(px+9,py)); diamond.line(to:point(px,py+9))
    diamond.line(to:point(px-9,py)); diamond.close()
    flowerColor.setFill(); diamond.fill()
    text("Flower",px-35,py+15,90,25,15,flowerColor,true,true)
}
for target in targets {
    let color = target.alliance == "BLUE" ? blue : red
    let (x,y) = field(target.x,target.y)
    if target.name.contains("bumper") { rectangle(x-18,y-18,36,36,color.withAlphaComponent(0.15)) }
    color.setFill(); NSBezierPath(ovalIn:NSRect(x:x-6,y:Double(height)-y-6,width:12,height:12)).fill()
    let angle = target.heading*Double.pi/180
    arrow(x+12*cos(angle),y-12*sin(angle),x+55*cos(angle),y-55*sin(angle),color,3)
    var labelY = y-37
    if target.code == "BR" || target.code == "RF1" || target.code == "RF2" { labelY = y+20 }
    text(target.code,x-40,labelY,80,30,20,color,true,true)
}
for alliance in ["BLUE","RED"] {
    let left = alliance == "BLUE", x = left ? 40.0 : 1540.0
    let color = left ? blue : red
    text(alliance + " TARGETS",x,175,320,42,27,color,true)
    for (index,target) in targets.filter({$0.alliance == alliance}).enumerated() {
        let y = 250.0+150.0*Double(index)
        text(target.code + "  " + target.name,x,y,320,37,23,color,true)
        text(String(format:"(%.2f, %.2f)  •  %.0f°",target.x,target.y,target.heading),x,y+42,320,36,23,ink)
        if target.servo.isFinite { text(String(format:"Turret %.2f",target.servo),x,y+82,320,30,20,ink) }
    }
}
arrow(cx,cy+72*scale+5,cx,cy+72*scale+28,ink,3)
text("AUDIENCE / SPECTATORS  •  Y = −72",535,1260,830,45,24,ink,true,true)
text("Colored dots are programmed robot-center poses in inches. Arrows show final heading.",100,1330,1700,35,22,ink,false,true)
text("TU06 pp. 64–73: tape regions / flower wall anchors shown. Hive silhouettes remain schematic.",100,1372,1700,35,21,ink,false,true)
NSGraphicsContext.restoreGraphicsState()
let output = root.appendingPathComponent("doc/BUMPER_HIVE_POSITIONS.png")
try bitmap.representation(using: .png, properties: [:])!.write(to: output)
print("Wrote " + output.path)
