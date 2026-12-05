//
//  Scan2SimCapture.swift
//  StrayScanner
//
//  촬영 쪽 도우미 (FUTURE-DRIVE 팀 추가분) — 서버 엔진이 실제로 쓰는 기준에 맞춘 것.
//   · Scan2SimGuide    녹화 중 걸은 거리 · 지나온 곳으로 되돌아왔는지
//   · Scan2SimPrecheck 올리기 전에 서버 입력 검사와 같은 조건을 폰에서 먼저 봄
//   · Scan2SimImport   문서 폴더에 넣은 촬영 폴더(다른 기기에서 찍은 것 등)를 목록에 등록
//  기준값의 출처: recon/scan2sim/stray.py (MIN_ROWS · MIN_S · COUNT_TOL) · stray_revisit.py · docs/capture_guide.md
//

import CoreData
import Foundation
import UIKit
import simd

// MARK: - 녹화 중 안내

final class Scan2SimGuide {
    static let holdSeconds: TimeInterval = 1.0      // 시작하고 가만히 있을 시간 (엔진이 처음 1초를 버림)
    static let minDistance: Float = 5.0             // 이보다 적게 걸으면 "촬영 범위가 좁음"
    static let maxSeconds: TimeInterval = 300       // 한 번에 5분 안쪽
    static let step: Float = 0.1                    // 이만큼 움직였을 때만 거리로 셈 (제자리 떨림을 거리로 세지 않게)
    static let crumbStep: Float = 0.5               // 지나온 자리를 남기는 간격
    // 되돌아옴: 엔진(stray_revisit)이 "다시 본 곳"으로 치는 조건(20초 넘게 앞 · 수평 1.5 m 안)에,
    // 그 사이 걸은 거리 조건을 더함 — 제자리에 20초 서 있는 것을 되돌아옴으로 세지 않게.
    // 처음 20 m 로 뒀더니 복도를 21 m 가서 되돌아온 촬영(12.05)에서 안 걸림(왕복은 그 사이 거리가 돌아선 곳까지의 두 배뿐) → 5 m
    static let revisitRadius: Float = 1.5
    static let revisitGap: TimeInterval = 20
    static let revisitPath: Float = 5

    private(set) var distance: Float = 0            // 걸은 거리 (m)
    private(set) var revisiting = false             // 지금 지나온 곳 근처에 있음
    private(set) var revisitCount = 0               // 되돌아온 횟수
    private var start: TimeInterval?
    private var now: TimeInterval = 0
    private var anchor: simd_float3?
    private var crumbs: [(p: simd_float3, t: TimeInterval, path: Float)] = []

    var elapsed: TimeInterval { start.map { now - $0 } ?? 0 }

    func reset() {
        distance = 0
        revisiting = false
        revisitCount = 0
        start = nil
        now = 0
        anchor = nil
        crumbs.removeAll()
    }

    /// 녹화 중 프레임마다. tracking = 위치 추적이 정상인지 (아니면 시간만 흐름)
    func update(position p: simd_float3, timestamp t: TimeInterval, tracking: Bool) {
        if start == nil { start = t }
        now = t
        guard tracking else { return }
        guard let a = anchor else {
            anchor = p
            crumbs.append((p, t, 0))
            return
        }
        let d = simd_distance(p, a)
        if d < Scan2SimGuide.step { return }
        anchor = p
        if d > 1.0 { return }                       // 자세가 튐 — 거리로 세지 않음
        distance += d
        if let last = crumbs.last, distance - last.path >= Scan2SimGuide.crumbStep {
            crumbs.append((p, t, distance))
        }
        var near = false
        for c in crumbs {
            if t - c.t < Scan2SimGuide.revisitGap { break }             // 시간 순 — 뒤는 더 최근
            if distance - c.path < Scan2SimGuide.revisitPath { break }
            let dx = p.x - c.p.x, dz = p.z - c.p.z                      // ARKit 세계는 y 가 위 — 수평 거리
            if dx * dx + dz * dz <= Scan2SimGuide.revisitRadius * Scan2SimGuide.revisitRadius {
                near = true
                break
            }
        }
        if near && !revisiting { revisitCount += 1 }
        revisiting = near
    }
}

// MARK: - 올리기 전 검사

struct Scan2SimPrecheck {
    static let minRows = 100
    static let minSeconds = 2.0
    static let countTolerance = 2
    static let maxBytes: Int64 = 4 * 1024 * 1024 * 1024

    var errors: [String] = []
    var warnings: [String] = []
    var bytes: Int64 = 0
    var rows = 0
    var seconds = 0.0
    var depthCount = 0

    var summary: String {
        String(format: "%.0f MB · %.0f초 · 자세 %d줄 · 깊이 %d장", Double(bytes) / 1_048_576, seconds, rows, depthCount)
    }

    /// odometry.csv 의 자세 줄 수와 처음 ~ 끝 시간
    static func odometrySpan(_ url: URL) -> (rows: Int, seconds: Double) {
        guard let text = try? String(contentsOf: url, encoding: .utf8) else { return (0, 0) }
        var rows = 0
        var first: Double?
        var last = 0.0
        for line in text.split(whereSeparator: { $0 == "\n" || $0 == "\r\n" }) {
            guard let head = line.split(separator: ",", maxSplits: 1).first,
                  let t = Double(head.trimmingCharacters(in: .whitespaces)) else { continue }   // 머리 줄은 숫자가 아님
            rows += 1
            if first == nil { first = t }
            last = t
        }
        return (rows, first.map { last - $0 } ?? 0)
    }

    private static func pngCount(_ dir: URL) -> Int? {
        guard let names = try? FileManager.default.contentsOfDirectory(atPath: dir.path) else { return nil }
        return names.filter { $0.hasSuffix(".png") }.count
    }

    private static func folderBytes(_ dir: URL) -> Int64 {
        guard let e = FileManager.default.enumerator(at: dir, includingPropertiesForKeys: [.fileSizeKey]) else { return 0 }
        var total: Int64 = 0
        for case let f as URL in e {
            total += Int64((try? f.resourceValues(forKeys: [.fileSizeKey]))?.fileSize ?? 0)
        }
        return total
    }

    static func run(_ dir: URL) -> Scan2SimPrecheck {
        var r = Scan2SimPrecheck()
        let fm = FileManager.default
        var missing: [String] = []
        for name in ["rgb.mp4", "odometry.csv", "camera_matrix.csv"] where !fm.fileExists(atPath: dir.appendingPathComponent(name).path) {
            missing.append(name)
        }
        let depth = pngCount(dir.appendingPathComponent("depth"))
        if depth == nil { missing.append("depth/") }
        if !missing.isEmpty {
            r.errors.append("촬영 폴더에 필요한 파일이 없음: \(missing.joined(separator: ", "))")
        }
        r.bytes = folderBytes(dir)
        let span = odometrySpan(dir.appendingPathComponent("odometry.csv"))
        r.rows = span.rows
        r.seconds = span.seconds
        r.depthCount = depth ?? 0
        if r.rows > 0 && (r.rows < minRows || r.seconds < minSeconds) {
            r.errors.append("촬영이 너무 짧음 — \(minRows)장 · \(Int(minSeconds))초보다 길게 찍을 것")
        }
        if let depth = depth {
            if depth == 0 {
                r.errors.append("깊이 파일이 없음 — 라이다가 없는 기기로 찍은 촬영본은 서버에서 맵을 만들 수 없음")
            } else if r.rows > 0 {
                let diff = abs(depth - r.rows)
                if diff > countTolerance {
                    r.errors.append("깊이 \(depth)장과 자세 \(r.rows)줄의 수가 \(diff)개 다름 — 촬영이 덜 저장됐을 수 있음")
                } else if diff > 0 {
                    r.warnings.append("깊이와 자세의 수가 \(diff)개 다름")
                }
            }
        }
        if let confidence = pngCount(dir.appendingPathComponent("confidence")), confidence > 0 {
            // 있음
        } else if (depth ?? 0) > 0 {
            r.warnings.append("신뢰도 그림(confidence/)이 없음 — 서버가 3 m 안의 깊이를 모두 씀")
        }
        if r.bytes > maxBytes {
            r.errors.append("촬영본이 4 GB 를 넘음 — 서버가 받지 않음. 더 짧게 나눠 찍을 것")
        }
        return r
    }
}

// MARK: - 촬영 폴더 가져오기

enum Scan2SimImport {
    /// 문서 폴더에 있는데 목록에 없는 촬영 폴더(rgb.mp4 · odometry.csv 가 든 폴더)를 목록에 등록함.
    /// Finder · 파일 앱으로 넣은 촬영본(다른 기기에서 찍은 것 등)을 이 앱에서 올릴 수 있게 됨. 등록한 수를 돌려줌
    @discardableResult
    static func registerOrphans() -> Int {
        guard let app = UIApplication.shared.delegate as? AppDelegate else { return 0 }
        let context = app.persistentContainer.viewContext
        let fm = FileManager.default
        guard let docs = fm.urls(for: .documentDirectory, in: .userDomainMask).first,
              let items = try? fm.contentsOfDirectory(at: docs, includingPropertiesForKeys: [.isDirectoryKey, .contentModificationDateKey]),
              let entity = NSEntityDescription.entity(forEntityName: "Recording", in: context) else { return 0 }
        let existing = (try? context.fetch(NSFetchRequest<Recording>(entityName: "Recording"))) ?? []
        let known = Set(existing.compactMap { $0.directoryPath()?.lastPathComponent })
        var added = 0
        for dir in items {
            let name = dir.lastPathComponent
            let values = try? dir.resourceValues(forKeys: [.isDirectoryKey, .contentModificationDateKey])
            guard values?.isDirectory == true, !known.contains(name),
                  fm.fileExists(atPath: dir.appendingPathComponent("rgb.mp4").path),
                  fm.fileExists(atPath: dir.appendingPathComponent("odometry.csv").path) else { continue }
            let span = Scan2SimPrecheck.odometrySpan(dir.appendingPathComponent("odometry.csv"))
            let recording = Recording(entity: entity, insertInto: context)
            recording.id = UUID()
            recording.duration = span.seconds
            recording.createdAt = values?.contentModificationDate ?? Date()
            recording.name = "가져온 촬영 \(name)"
            recording.rgbFilePath = "\(name)/rgb.mp4"
            recording.depthFilePath = "\(name)/depth"
            added += 1
            Scan2SimLog.write("촬영 폴더를 목록에 등록: \(name) (\(span.rows)줄 · \(Int(span.seconds))초)")
        }
        if added > 0 {
            do {
                try context.save()
            } catch {
                Scan2SimLog.write("촬영 폴더 등록을 저장하지 못함: \(error.localizedDescription)")
                return 0
            }
        }
        return added
    }
}
