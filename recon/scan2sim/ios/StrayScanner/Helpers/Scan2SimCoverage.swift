//
//  Scan2SimCoverage.swift
//  StrayScanner
//
//  촬영 화면에 "덜 찍힌 곳"을 파랗게 겹쳐 보여 줌 (FUTURE-DRIVE 팀 추가분).
//  화면 전체를 파란 반투명 막으로 덮고, 녹화 중에 믿을 만한 깊이(신뢰도 높음 · maxDepth 안)로 충분히 찍힌 자리만
//  라이다 실시간 메시(ARMeshAnchor)의 그 면 모양대로 걷어 냄 → 파랗게 남은 곳이 더 찍을 곳.
//  (처음에는 메시 중 안 찍힌 면만 파랗게 그렸는데, 메시가 3~4 m 안에서만 생겨 먼 곳 · 바닥이 "표시 안 됨"으로 보여 12.05 에 뒤집음)
//  저장하는 파일(rgb.mp4 · odometry.csv · depth/ …)은 건드리지 않고 화면 표시만 함.
//

import ARKit
import SceneKit
import UIKit

final class Scan2SimCoverage {
    static let enabledKey = "scan2sim.coverage"
    static var wanted: Bool { UserDefaults.standard.bool(forKey: enabledKey) }
    static var meshSupported: Bool { ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) }

    // 조정 값 — 실기기(라이다)에서 맞출 것
    static let voxel: Float = 0.10          // 찍힌 자리를 기억하는 칸 크기 (m)
    static let maxDepth: Float = 3.5        // 이 거리 안에서 본 것만 "찍힘"으로 셈 (서버 엔진: 신뢰도 2 는 5 m · 신뢰도 1 은 3 m 까지 씀)
    static let depthStride = 3              // 깊이 그림(256×192)을 몇 화소마다 볼지
    static let sampleEvery = 10             // 몇 프레임마다 깊이를 볼지 (60 fps → 초당 6번)
    static let refreshSeconds = 0.5         // 파란 면을 다시 그리는 간격
    static let rebuildRange: Float = 7.0    // 카메라에서 이보다 먼 메시 덩어리는 다시 만들지 않음 — 찍힘은 maxDepth 안에서만 바뀌므로.
                                            // (12.05 실측: 메시가 50만 면으로 늘면 전부 다시 만드느라 저장 프레임이 초당 58 → 42장으로 떨어짐)
    static let minUncovered = 2             // 세 꼭짓점 중 이만큼 안 찍혔으면 그 면을 파랗게 둠
    static let minHits: UInt8 = 3           // 한 칸을 이만큼의 서로 다른 프레임에서 봐야 "찍힘" (초당 6번 보므로 약 0.5초) — 스치기만 한 곳은 남김
    static let skipSeconds: TimeInterval = 1.0   // 녹화 시작 뒤 이만큼은 세지 않음 (서버 엔진이 처음 1초를 버림)
    static let maxSpeed: Float = 1.5        // 이보다 빨리 움직인 프레임은 세지 않음 (서버 엔진이 초속 1.5 m 넘는 장을 버림)

    let view: ARSCNView
    private let session: ARSession
    private let label = UILabel()
    private let work = DispatchQueue(label: "scan2sim.coverage", qos: .utility)
    private let maskMaterial = SCNMaterial()            // 충분히 찍힌 면 — 색은 안 그리고 깊이만 적어 파란 막을 가림
    private let wireMaterial = SCNMaterial()            // 충분히 찍힌 면의 메시를 얇은 흰 선으로 (읽힌 모양을 보이려고)
    private let veil = SCNNode()                        // 화면 전체를 덮는 파란 막 (카메라에 붙어 따라다님)
    private var timer: Timer?

    // work 큐에서만 만짐
    private var covered: [Int64: UInt8] = [:]           // 칸 → 그 칸을 본 프레임 수 (minHits 에서 멈춤)
    private var nodes: [UUID: SCNNode] = [:]
    private var counts: [UUID: (left: Int, all: Int, floorLeft: Int, floorAll: Int)] = [:]

    // main 에서만 만짐
    private var frameCount = 0
    private var sampling = false
    private var recordStart: TimeInterval?
    private var refreshing = false
    private(set) var summary = "표시 준비 중"

    init(session: ARSession) {
        self.session = session
        view = ARSCNView(frame: .zero)
        view.session = session
        view.scene = SCNScene()
        view.automaticallyUpdatesLighting = false
        view.rendersCameraGrain = false
        view.rendersMotionBlur = false
        view.antialiasingMode = .none
        view.preferredFramesPerSecond = 30
        view.isUserInteractionEnabled = false           // 화면을 누르는 것은 아래 보기가 받음
        view.translatesAutoresizingMaskIntoConstraints = false

        // 화면 전체를 파랗게 덮고, 충분히 찍힌 면이 있는 자리만 걷어 냄.
        // 메시가 아직 안 생긴 먼 곳 · 못 읽은 곳도 파랗게 남음 (라이다 메시는 3~4 m 안에서만 생김)
        maskMaterial.lightingModel = .constant
        maskMaterial.isDoubleSided = true
        maskMaterial.colorBufferWriteMask = []
        maskMaterial.writesToDepthBuffer = true

        wireMaterial.diffuse.contents = UIColor.white
        wireMaterial.lightingModel = .constant
        wireMaterial.isDoubleSided = true
        wireMaterial.fillMode = .lines
        wireMaterial.transparency = 0.45
        wireMaterial.blendMode = .alpha
        wireMaterial.writesToDepthBuffer = false

        let veilMaterial = SCNMaterial()
        veilMaterial.diffuse.contents = UIColor(red: 0.10, green: 0.45, blue: 1.0, alpha: 1.0)
        veilMaterial.lightingModel = .constant
        veilMaterial.isDoubleSided = true
        veilMaterial.transparency = 0.38
        veilMaterial.blendMode = .alpha
        veilMaterial.writesToDepthBuffer = false
        veilMaterial.readsFromDepthBuffer = true
        let plane = SCNPlane(width: 400, height: 400)
        plane.materials = [veilMaterial]
        veil.geometry = plane
        veil.position = SCNVector3(0, 0, -20)           // 찍힌 면(3.5 m 안)보다 늘 뒤
        veil.renderingOrder = 10

        label.translatesAutoresizingMaskIntoConstraints = false
        label.font = UIFont.monospacedDigitSystemFont(ofSize: 13, weight: .semibold)
        label.textColor = .white
        label.backgroundColor = UIColor.black.withAlphaComponent(0.45)
        label.layer.cornerRadius = 6
        label.layer.masksToBounds = true
        label.textAlignment = .center
        label.text = Scan2SimCoverage.meshSupported ? "  덜 찍힌 곳: 준비 중  " : "  라이다 없음 — 덜 찍힌 곳 표시 안 됨  "
        view.addSubview(label)
        NSLayoutConstraint.activate([
            label.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            label.topAnchor.constraint(equalTo: view.topAnchor, constant: 44),      // 위쪽 안내(걸은 거리) 아래
            label.heightAnchor.constraint(equalToConstant: 24)
        ])
    }

    func start() {
        if timer != nil || !Scan2SimCoverage.meshSupported { return }
        if veil.parent == nil, let pov = view.pointOfView { pov.addChildNode(veil) }
        timer = Timer.scheduledTimer(withTimeInterval: Scan2SimCoverage.refreshSeconds, repeats: true) { [weak self] _ in
            self?.refresh()
        }
    }

    func stop() {
        timer?.invalidate()
        timer = nil
    }

    /// 녹화를 새로 시작할 때 — 찍힌 자리 기억을 비움 (앞 촬영에서 본 곳은 이번 촬영본에 없음)
    func reset() {
        recordStart = nil
        work.async { self.covered.removeAll(); self.counts.removeAll() }      // counts 를 비우면 먼 덩어리도 한 번 다시 만듦
    }

    /// 프레임마다 부름. 녹화 중일 때만, 몇 프레임에 한 번 깊이를 보고 찍힌 자리를 기억함.
    /// speed = 지금 카메라가 움직이는 빠르기 (m/s). 서버 엔진이 버리는 프레임(처음 1초 · 너무 빠른 장)은 세지 않음
    func feed(_ frame: ARFrame, recording: Bool, speed: Float) {
        frameCount += 1
        guard recording else {
            recordStart = nil
            return
        }
        if recordStart == nil { recordStart = frame.timestamp }
        guard frame.timestamp - (recordStart ?? frame.timestamp) >= Scan2SimCoverage.skipSeconds,
              speed <= Scan2SimCoverage.maxSpeed,
              frameCount % Scan2SimCoverage.sampleEvery == 0, !sampling,
              let scene = frame.sceneDepth, let confidence = scene.confidenceMap else { return }
        sampling = true
        let depth = scene.depthMap
        let intrinsics = frame.camera.intrinsics
        let resolution = frame.camera.imageResolution
        let transform = frame.camera.transform
        work.async {
            self.sample(depth: depth, confidence: confidence, intrinsics: intrinsics, resolution: resolution, transform: transform)
            DispatchQueue.main.async { self.sampling = false }
        }
    }

    // MARK: - 찍힌 자리 기억

    private static func key(_ x: Float, _ y: Float, _ z: Float) -> Int64 {
        let inv = 1 / voxel
        let ix = Int64((x * inv).rounded(.down)) & 0x1FFFFF
        let iy = Int64((y * inv).rounded(.down)) & 0x1FFFFF
        let iz = Int64((z * inv).rounded(.down)) & 0x1FFFFF
        return (ix << 42) | (iy << 21) | iz
    }

    private func sample(depth: CVPixelBuffer, confidence: CVPixelBuffer, intrinsics: simd_float3x3, resolution: CGSize, transform: simd_float4x4) {
        CVPixelBufferLockBaseAddress(depth, .readOnly)
        CVPixelBufferLockBaseAddress(confidence, .readOnly)
        defer {
            CVPixelBufferUnlockBaseAddress(confidence, .readOnly)
            CVPixelBufferUnlockBaseAddress(depth, .readOnly)
        }
        guard let dBase = CVPixelBufferGetBaseAddress(depth), let cBase = CVPixelBufferGetBaseAddress(confidence) else { return }
        let w = CVPixelBufferGetWidth(depth), h = CVPixelBufferGetHeight(depth)
        if CVPixelBufferGetWidth(confidence) != w || CVPixelBufferGetHeight(confidence) != h || resolution.width <= 0 || resolution.height <= 0 { return }
        let dRow = CVPixelBufferGetBytesPerRow(depth), cRow = CVPixelBufferGetBytesPerRow(confidence)
        // 내부 값은 색 영상 크기 기준 — 깊이 그림 크기로 줄임
        let sx = Float(w) / Float(resolution.width), sy = Float(h) / Float(resolution.height)
        let fx = intrinsics[0][0] * sx, fy = intrinsics[1][1] * sy
        let cx = intrinsics[2][0] * sx, cy = intrinsics[2][1] * sy
        if fx <= 0 || fy <= 0 { return }
        let high = UInt8(ARConfidenceLevel.high.rawValue)
        let step = Scan2SimCoverage.depthStride
        var seen = Set<Int64>()                               // 이 프레임이 본 칸 — 한 프레임은 칸마다 한 번만 셈
        for v in stride(from: 0, to: h, by: step) {
            let dLine = dBase.advanced(by: v * dRow).assumingMemoryBound(to: Float32.self)
            let cLine = cBase.advanced(by: v * cRow).assumingMemoryBound(to: UInt8.self)
            for u in stride(from: 0, to: w, by: step) {
                let d = dLine[u]
                if cLine[u] != high || !(d > 0) || d > Scan2SimCoverage.maxDepth { continue }
                // ARKit 카메라 좌표: x 오른쪽 · y 위 · z 뒤 (보는 쪽이 −z)
                let p = simd_float4((Float(u) - cx) / fx * d, -(Float(v) - cy) / fy * d, -d, 1)
                let q = transform * p
                seen.insert(Scan2SimCoverage.key(q.x, q.y, q.z))
            }
        }
        for k in seen {
            let n = covered[k] ?? 0
            if n < Scan2SimCoverage.minHits { covered[k] = n + 1 }
        }
    }

    // MARK: - 파란 면 그리기

    private func refresh() {
        if refreshing || view.isHidden { return }
        if veil.parent == nil, let pov = view.pointOfView { pov.addChildNode(veil) }
        guard let frame = session.currentFrame else { return }
        let anchors = frame.anchors.compactMap({ $0 as? ARMeshAnchor })
        let eye = frame.camera.transform.columns.3
        refreshing = true
        work.async {
            var seen = Set<UUID>()
            var left = 0, all = 0, floorLeft = 0, floorAll = 0
            for anchor in anchors {
                seen.insert(anchor.identifier)
                let o = anchor.transform.columns.3
                let far = simd_distance(simd_float3(o.x, o.y, o.z), simd_float3(eye.x, eye.y, eye.z)) > Scan2SimCoverage.rebuildRange
                if far, self.nodes[anchor.identifier] != nil, let c = self.counts[anchor.identifier] {
                    left += c.left; all += c.all; floorLeft += c.floorLeft; floorAll += c.floorAll
                    continue
                }
                let built = self.build(anchor)
                self.counts[anchor.identifier] = (built.left, built.all, built.floorLeft, built.floorAll)
                left += built.left
                all += built.all
                floorLeft += built.floorLeft
                floorAll += built.floorAll
                let node: SCNNode
                if let n = self.nodes[anchor.identifier] {
                    node = n
                } else {
                    node = SCNNode()
                    node.renderingOrder = -10
                    self.nodes[anchor.identifier] = node
                    self.view.scene.rootNode.addChildNode(node)
                }
                node.simdTransform = anchor.transform
                node.geometry = built.geometry
            }
            for id in self.nodes.keys.filter({ !seen.contains($0) }) {
                self.nodes[id]?.removeFromParentNode()
                self.nodes[id] = nil
                self.counts[id] = nil
            }
            let cells = self.covered.values.reduce(0) { $0 + ($1 >= Scan2SimCoverage.minHits ? 1 : 0) }
            DispatchQueue.main.async {
                let percent = all > 0 ? Int((Double(left) / Double(all) * 100).rounded()) : 0
                self.label.text = all > 0 ? "  덜 찍힌 곳 \(percent) %  " : "  덜 찍힌 곳: 주변을 읽는 중  "
                self.summary = "메시 \(anchors.count)개 · 면 \(all) 중 파란 면 \(left) · 바닥 면 \(floorAll) 중 파란 면 \(floorLeft) · 찍힌 칸 \(cells)"
                self.refreshing = false
            }
        }
    }

    private func build(_ anchor: ARMeshAnchor) -> (geometry: SCNGeometry?, left: Int, all: Int, floorLeft: Int, floorAll: Int) {
        let g = anchor.geometry
        let vCount = g.vertices.count
        let faces = g.faces
        if vCount == 0 || faces.count == 0 || faces.bytesPerIndex != 4 || faces.indexCountPerPrimitive != 3 { return (nil, 0, 0, 0, 0) }
        let vStride = g.vertices.stride
        let vBase = g.vertices.buffer.contents().advanced(by: g.vertices.offset)
        let m = anchor.transform
        var done = [Bool](repeating: false, count: vCount)
        for i in 0..<vCount {
            let p = vBase.advanced(by: i * vStride).assumingMemoryBound(to: Float.self)
            let q = m * simd_float4(p[0], p[1], p[2], 1)
            done[i] = (covered[Scan2SimCoverage.key(q.x, q.y, q.z)] ?? 0) >= Scan2SimCoverage.minHits
        }
        // 면 분류(바닥 · 벽 …)는 진단 기록에만 씀 — 바닥이 메시로 잡히는지, 파랗게 남는지 보려고
        var cBase: UnsafeMutableRawPointer?
        var cStride = 0
        if let c = g.classification, c.count == faces.count, c.format == .uchar {
            cBase = c.buffer.contents().advanced(by: c.offset)
            cStride = c.stride
        }
        let floor = UInt8(ARMeshClassification.floor.rawValue)
        var floorLeft = 0, floorAll = 0
        let fBase = faces.buffer.contents().assumingMemoryBound(to: UInt32.self)
        var blue = [UInt32](), green = [UInt32]()
        blue.reserveCapacity(faces.count * 3)
        green.reserveCapacity(faces.count * 3)
        for t in 0..<faces.count {
            let a = fBase[t * 3], b = fBase[t * 3 + 1], c = fBase[t * 3 + 2]
            if Int(a) >= vCount || Int(b) >= vCount || Int(c) >= vCount { continue }
            let missing = (done[Int(a)] ? 0 : 1) + (done[Int(b)] ? 0 : 1) + (done[Int(c)] ? 0 : 1)
            let isLeft = missing >= Scan2SimCoverage.minUncovered
            if let cb = cBase, cb.advanced(by: t * cStride).assumingMemoryBound(to: UInt8.self).pointee == floor {
                floorAll += 1
                if isLeft { floorLeft += 1 }
            }
            if isLeft {
                blue.append(a); blue.append(b); blue.append(c)
            } else {
                green.append(a); green.append(b); green.append(c)
            }
        }
        let left = blue.count / 3
        let source = SCNGeometrySource(data: Data(bytes: vBase, count: vStride * vCount), semantic: .vertex, vectorCount: vCount,
                                       usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: MemoryLayout<Float>.size,
                                       dataOffset: 0, dataStride: vStride)
        if green.isEmpty { return (nil, left, faces.count, floorLeft, floorAll) }
        let element = green.withUnsafeBufferPointer { buf in
            SCNGeometryElement(data: Data(buffer: buf), primitiveType: .triangles, primitiveCount: green.count / 3, bytesPerIndex: MemoryLayout<UInt32>.size)
        }
        let geometry = SCNGeometry(sources: [source], elements: [element, element])     // 같은 면을 두 번: 막 가리기 + 흰 선
        geometry.materials = [maskMaterial, wireMaterial]
        return (geometry, left, faces.count, floorLeft, floorAll)
    }
}
