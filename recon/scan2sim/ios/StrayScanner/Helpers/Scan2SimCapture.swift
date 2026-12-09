//
//  Scan2SimCapture.swift
//  StrayScanner
//
//  촬영 쪽 도우미 (FUTURE-DRIVE 팀 추가분) — 서버 엔진이 실제로 쓰는 기준에 맞춘 것.
//   · Scan2SimGuide    녹화 중 걸은 거리 · 지나온 곳으로 되돌아왔는지
//   · Scan2SimPrecheck 올리기 전에 서버 입력 검사와 같은 조건을 폰에서 먼저 봄
//   · Scan2SimImport   문서 폴더에 넣은 촬영 폴더(다른 기기에서 찍은 것 등)를 목록에 등록
//  기준값의 출처: recon/scan2sim/stray.py (MIN_ROWS · MIN_S · COUNT_TOL · MISS_FRAC · MISS_RUN) · stray_revisit.py · docs/capture_guide.md
//

import ARKit
import AVFoundation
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
    static let missFraction = 0.01                  // 자세 줄의 깊이 · 신뢰도 파일이 빠져도 되는 비율 (적어도 countTolerance 장) — stray.MISS_FRAC
    static let missRun = 30                         // 이어서 빠져도 되는 장 수 (60장/초에서 0.5 초) — stray.MISS_RUN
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

    /// odometry.csv 의 자세 줄 수 · 처음 ~ 끝 시간 · 줄마다 frame 번호(둘째 열 — 숫자가 아니면 -1)
    static func odometrySpan(_ url: URL) -> (rows: Int, seconds: Double, frames: [Int]) {
        guard let text = try? String(contentsOf: url, encoding: .utf8) else { return (0, 0, []) }
        var rows = 0
        var first: Double?
        var last = 0.0
        var frames: [Int] = []
        for line in text.split(whereSeparator: { $0 == "\n" || $0 == "\r\n" }) {
            let cols = line.split(separator: ",", maxSplits: 2, omittingEmptySubsequences: false)
            guard let head = cols.first,
                  let t = Double(head.trimmingCharacters(in: .whitespaces)) else { continue }   // 머리 줄은 숫자가 아님
            rows += 1
            if first == nil { first = t }
            last = t
            frames.append(cols.count > 1 ? Int(cols[1].trimmingCharacters(in: .whitespaces)) ?? -1 : -1)
        }
        return (rows, first.map { last - $0 } ?? 0, frames)
    }

    /// 줄마다 짝지을 파일 번호 — frame 번호가 0 이상이고 차례대로 커지면 그 번호, 아니면 줄 번호 (stray.frame_ids 를 줄인 것)
    static func fileIds(_ frames: [Int]) -> (ids: [Int], gaps: Bool) {
        let row = Array(0..<frames.count)
        guard let f0 = frames.first, f0 >= 0, zip(frames, frames.dropFirst()).allSatisfy({ $0 < $1 }) else { return (row, false) }
        return (frames, frames != row)
    }

    /// 빠진 파일 수 · 가장 길게 이어서 빠진 장 수 · 자세 줄에 없는 파일 수로 판정 (stray.validate 의 count 와 같은 규칙)
    static func judgeFiles(_ sub: String, names: Set<String>, ids: [Int], gaps: Bool) -> (error: String?, warning: String?) {
        var missing = 0, run = 0, longest = 0
        for i in ids {
            if names.contains(String(format: "%06d.png", i)) {
                run = 0
            } else {
                missing += 1
                run += 1
                longest = max(longest, run)
            }
        }
        let n = ids.count
        let extra = gaps ? 0 : names.count - (n - missing)          // frame 번호가 건너뛰는 촬영은 건너뛴 번호의 파일이 남아도 됨
        var err: [String] = [], warn: [String] = []
        if missing > 0 {
            let limit = max(countTolerance, Int(missFraction * Double(n)))
            let msg = String(format: "\(sub)/ 파일이 자세 \(n)줄 중 \(missing)개 빠짐 (%.2f %%, 가장 길게 이어서 \(longest)장)", 100 * Double(missing) / Double(max(n, 1)))
            if missing > limit || longest > missRun {
                err.append(msg + " — \(Int(missFraction * 100)) %(\(limit)개) · 이어서 \(missRun)장까지만 받음. 촬영이 덜 저장됐을 수 있음")
            } else {
                warn.append(msg + " — 그 장은 깊이 없이 넘어감")
            }
        }
        if extra > countTolerance {
            err.append("\(sub)/ 에 자세 줄에 없는 파일이 \(extra)개 더 있음 — 다른 촬영과 섞였거나 자세가 덜 저장됐음")
        } else if extra > 0 {
            warn.append("\(sub)/ 에 자세 줄에 없는 파일이 \(extra)개 더 있음")
        }
        return (err.isEmpty ? nil : err.joined(separator: " / "), warn.isEmpty ? nil : warn.joined(separator: " / "))
    }

    private static func pngNames(_ dir: URL) -> Set<String>? {
        guard let names = try? FileManager.default.contentsOfDirectory(atPath: dir.path) else { return nil }
        return Set(names.filter { $0.hasSuffix(".png") })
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
        let depthNames = pngNames(dir.appendingPathComponent("depth"))
        let depth = depthNames?.count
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
        let (ids, gaps) = fileIds(span.frames)
        if let names = depthNames {
            if names.isEmpty {
                r.errors.append("깊이 파일이 없음 — 라이다가 없는 기기로 찍은 촬영본은 서버에서 맵을 만들 수 없음")
            } else if r.rows > 0 {
                let j = judgeFiles("depth", names: names, ids: ids, gaps: gaps)
                if let e = j.error { r.errors.append(e) }
                if let w = j.warning { r.warnings.append(w) }
            }
        }
        if let confidence = pngNames(dir.appendingPathComponent("confidence")), !confidence.isEmpty {
            if r.rows > 0 && (depth ?? 0) > 0 {
                let j = judgeFiles("confidence", names: confidence, ids: ids, gaps: gaps)
                if let e = j.error { r.errors.append(e) }
                if let w = j.warning { r.warnings.append(w) }
            }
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

// MARK: - 녹화 중 노출 · 화이트밸런스 고정

/// scan2sim: 폰은 프레임마다 자동 노출 · 자동 화이트밸런스를 바꿔 같은 자리가 프레임마다 다른 밝기 · 색으로 찍힘
/// (한 방에서 프레임 사이 밝기가 0.62~1.45배로 흔들림) — 이 영상으로 입힌 텍스처가 얼룩짐.
/// 녹화를 시작하는 순간(그때까지 미리보기에서 자동 노출이 이미 맞춰져 있음)의 값으로 고정하고, 녹화가 끝나면 자동으로 되돌림.
/// iOS 16 이상 (ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera). 저장하는 파일은 바뀌지 않음.
enum Scan2SimExposureLock {
    static let enabledKey = "scan2sim.lockExposure"
    /// 설정을 한 번도 안 건드렸으면 켜짐
    static var wanted: Bool { UserDefaults.standard.object(forKey: enabledKey) as? Bool ?? true }

    private static var lockedDevice: AVCaptureDevice?       // main 에서만 만짐 — 고정을 건 카메라 (풀 때 그대로 씀)

    /// 노출 · 화이트밸런스를 지금 값으로 고정. 실패해도 녹화는 그대로 되게 기록만 남김
    static func lock() {
        guard lockedDevice == nil else { return }
        guard #available(iOS 16.0, *) else {
            Scan2SimLog.write("밝기 · 색 고정: iOS 16 미만이라 건너뜀")
            return
        }
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera else {
            Scan2SimLog.write("밝기 · 색 고정: ARKit 카메라를 얻지 못해 건너뜀")
            return
        }
        do {
            try device.lockForConfiguration()
        } catch {
            Scan2SimLog.write("밝기 · 색 고정 실패: \(error.localizedDescription)")
            return
        }
        defer { device.unlockForConfiguration() }
        var exposure = false, balance = false
        if device.isExposureModeSupported(.locked) {
            device.exposureMode = .locked
            exposure = true
        }
        if device.isWhiteBalanceModeSupported(.locked) {
            device.whiteBalanceMode = .locked
            balance = true
        }
        if !exposure && !balance {
            Scan2SimLog.write("밝기 · 색 고정: 이 카메라는 고정을 지원하지 않음")
            return
        }
        lockedDevice = device
        let seconds = CMTimeGetSeconds(device.exposureDuration)
        let shutter = seconds > 0 ? "1/\(Int((1 / seconds).rounded()))" : "?"
        let g = device.deviceWhiteBalanceGains
        Scan2SimLog.write("밝기 · 색 고정: 노출 \(exposure) · 화이트밸런스 \(balance) · 노출 시간 \(shutter) s · ISO \(String(format: "%.0f", device.iso)) · 화이트밸런스 게인 R \(String(format: "%.2f", g.redGain)) G \(String(format: "%.2f", g.greenGain)) B \(String(format: "%.2f", g.blueGain))")
    }

    /// 고정을 풀고 자동으로 되돌림. 건 적이 없으면 아무것도 안 함
    static func unlock() {
        guard let device = lockedDevice else { return }
        lockedDevice = nil
        do {
            try device.lockForConfiguration()
        } catch {
            Scan2SimLog.write("밝기 · 색 자동으로 되돌리기 실패: \(error.localizedDescription)")
            return
        }
        defer { device.unlockForConfiguration() }
        if device.isExposureModeSupported(.continuousAutoExposure) {
            device.exposureMode = .continuousAutoExposure
        }
        if device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
            device.whiteBalanceMode = .continuousAutoWhiteBalance
        }
        Scan2SimLog.write("밝기 · 색 자동으로 되돌림")
    }
}
