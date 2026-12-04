//
//  Scan2SimCoverage.swift
//  StrayScanner
//
//  촬영 화면에 "덜 찍힌 곳"을 파랗게 겹쳐 보여 줌 (FUTURE-DRIVE 팀 추가분).
//  라이다가 만든 실시간 메시(ARMeshAnchor)를 카메라 화면 위에 파란 반투명으로 그리고,
//  녹화 중에 믿을 만한 깊이(신뢰도 높음 · maxDepth 안)로 찍힌 자리의 면은 지움 → 남은 파란 곳이 더 찍을 곳.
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
    static let minUncovered = 2             // 세 꼭짓점 중 이만큼 안 찍혔으면 그 면을 파랗게 둠
    static let minHits: UInt8 = 3           // 한 칸을 이만큼의 서로 다른 프레임에서 봐야 "찍힘" (초당 6번 보므로 약 0.5초) — 스치기만 한 곳은 남김
    static let skipSeconds: TimeInterval = 1.0   // 녹화 시작 뒤 이만큼은 세지 않음 (서버 엔진이 처음 1초를 버림)
    static let maxSpeed: Float = 1.5        // 이보다 빨리 움직인 프레임은 세지 않음 (서버 엔진이 초속 1.5 m 넘는 장을 버림)

    let view: ARSCNView
    private let session: ARSession
    private let label = UILabel()
    private let work = DispatchQueue(label: "scan2sim.coverage", qos: .utility)
    private let material = SCNMaterial()
    private var timer: Timer?

    // work 큐에서만 만짐
    private var covered: [Int64: UInt8] = [:]           // 칸 → 그 칸을 본 프레임 수 (minHits 에서 멈춤)
    private var nodes: [UUID: SCNNode] = [:]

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

        material.diffuse.contents = UIColor(red: 0.10, green: 0.45, blue: 1.0, alpha: 1.0)
        material.lightingModel = .constant
        material.isDoubleSided = true
        material.transparency = 0.45
        material.blendMode = .alpha
        material.writesToDepthBuffer = false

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
        work.async { self.covered.removeAll() }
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
        guard let anchors = session.currentFrame?.anchors.compactMap({ $0 as? ARMeshAnchor }) else { return }
        refreshing = true
        work.async {
            var seen = Set<UUID>()
            var left = 0, all = 0
            for anchor in anchors {
                seen.insert(anchor.identifier)
                let built = self.build(anchor)
                left += built.left
                all += built.all
                let node: SCNNode
                if let n = self.nodes[anchor.identifier] {
                    node = n
                } else {
                    node = SCNNode()
                    self.nodes[anchor.identifier] = node
                    self.view.scene.rootNode.addChildNode(node)
                }
                node.simdTransform = anchor.transform
                node.geometry = built.geometry
            }
            for id in self.nodes.keys.filter({ !seen.contains($0) }) {
                self.nodes[id]?.removeFromParentNode()
                self.nodes[id] = nil
            }
            let cells = self.covered.values.reduce(0) { $0 + ($1 >= Scan2SimCoverage.minHits ? 1 : 0) }
            DispatchQueue.main.async {
                let percent = all > 0 ? Int((Double(left) / Double(all) * 100).rounded()) : 0
                self.label.text = all > 0 ? "  덜 찍힌 곳 \(percent) %  " : "  덜 찍힌 곳: 주변을 읽는 중  "
                self.summary = "메시 \(anchors.count)개 · 면 \(all) 중 파란 면 \(left) · 찍힌 칸 \(cells)"
                self.refreshing = false
            }
        }
    }

    private func build(_ anchor: ARMeshAnchor) -> (geometry: SCNGeometry?, left: Int, all: Int) {
        let g = anchor.geometry
        let vCount = g.vertices.count
        let faces = g.faces
        if vCount == 0 || faces.count == 0 || faces.bytesPerIndex != 4 || faces.indexCountPerPrimitive != 3 { return (nil, 0, 0) }
        let vStride = g.vertices.stride
        let vBase = g.vertices.buffer.contents().advanced(by: g.vertices.offset)
        let m = anchor.transform
        var done = [Bool](repeating: false, count: vCount)
        for i in 0..<vCount {
            let p = vBase.advanced(by: i * vStride).assumingMemoryBound(to: Float.self)
            let q = m * simd_float4(p[0], p[1], p[2], 1)
            done[i] = (covered[Scan2SimCoverage.key(q.x, q.y, q.z)] ?? 0) >= Scan2SimCoverage.minHits
        }
        let fBase = faces.buffer.contents().assumingMemoryBound(to: UInt32.self)
        var indices = [UInt32]()
        indices.reserveCapacity(faces.count * 3)
        for t in 0..<faces.count {
            let a = fBase[t * 3], b = fBase[t * 3 + 1], c = fBase[t * 3 + 2]
            if Int(a) >= vCount || Int(b) >= vCount || Int(c) >= vCount { continue }
            let missing = (done[Int(a)] ? 0 : 1) + (done[Int(b)] ? 0 : 1) + (done[Int(c)] ? 0 : 1)
            if missing >= Scan2SimCoverage.minUncovered {
                indices.append(a)
                indices.append(b)
                indices.append(c)
            }
        }
        let left = indices.count / 3
        if left == 0 { return (nil, 0, faces.count) }
        let source = SCNGeometrySource(data: Data(bytes: vBase, count: vStride * vCount), semantic: .vertex, vectorCount: vCount,
                                       usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: MemoryLayout<Float>.size,
                                       dataOffset: 0, dataStride: vStride)
        let element = indices.withUnsafeBufferPointer { buf in
            SCNGeometryElement(data: Data(buffer: buf), primitiveType: .triangles, primitiveCount: left, bytesPerIndex: MemoryLayout<UInt32>.size)
        }
        let geometry = SCNGeometry(sources: [source], elements: [element])
        geometry.materials = [material]
        return (geometry, left, faces.count)
    }
}
