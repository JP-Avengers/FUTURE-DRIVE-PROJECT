//
//  RecordSessionViewController.swift
//  Stray Scanner
//
//  Created by Kenneth Blomqvist on 11/28/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

import Foundation
import UIKit
import Metal
import ARKit
import AVFoundation
import CoreData
import CoreMotion

let FpsDividers: [Int] = [1, 2, 4, 12, 60]
let AvailableFpsSettings: [Int] = FpsDividers.map { Int(60 / $0) }
let FpsUserDefaultsKey: String = "FPS"

class MetalView : UIView {
    override class var layerClass: AnyClass {
        get {
            return CAMetalLayer.self
        }
    }
    override var layer: CAMetalLayer {
        return super.layer as! CAMetalLayer
    }
}

class RecordSessionViewController : UIViewController, ARSessionDelegate {
    private var unsupported: Bool = false
    private var hasDepth: Bool = true
    private var noDepthNoticeShown: Bool = false
    private var coverage: Scan2SimCoverage?
    // scan2sim: 움직이는 빠르기 — 서버 엔진은 초속 1.5 m 넘는 장을 버리고, 전체가 초속 0.8 m 를 넘으면 "촬영 속도가 빠름" 주의를 붙임
    private static let warnSpeed: Float = 0.8
    private let speedLabel = UILabel()
    private var lastPosition: simd_float3?
    private var lastTimestamp: TimeInterval = 0
    private var speed: Float = 0                // 약 0.3초에 걸쳐 고르게 한 값 (m/s)
    private var fastFrames = 0                  // 녹화 중 warnSpeed 를 넘은 프레임 수
    private var recordedFrames = 0
    private let guide = Scan2SimGuide()         // 걸은 거리 · 되돌아옴
    private let infoLabel = UILabel()           // 녹화 중 위쪽 안내 (가만히 1초 · 걸은 거리 · 5분 넘음)
    private var guideFrames = 0
    // 화면으로 보는 추적 위험: 밝기 평균이 이보다 낮으면 "가려짐" (12.05 실측: 가렸을 때 4~6, 평소 150 안팎),
    private static let darkMean = 25
    private var sceneNote: String?
    private var arConfiguration: ARWorldTrackingConfiguration?
    private let session = ARSession()
    private let motionManager = CMMotionManager()
    private var renderer: CameraRenderer?
    private var updateLabelTimer: Timer?
    private var startedRecording: Date?
    private var dataContext: NSManagedObjectContext!
    private var datasetEncoder: DatasetEncoder?
    private let imuOperationQueue = OperationQueue()
    private var chosenFpsSetting: Int = 0
    @IBOutlet private var rgbView: MetalView!
    @IBOutlet private var depthView: MetalView!
    @IBOutlet private var recordButton: RecordButton!
    @IBOutlet private var timeLabel: UILabel!
    @IBOutlet weak var fpsButton: UIButton!
    var dismissFunction: Optional<() -> Void> = Optional.none
    
    func setDismissFunction(_ fn: Optional<() -> Void>) {
        self.dismissFunction = fn
    }
    override func viewWillAppear(_ animated: Bool) {
        self.chosenFpsSetting = UserDefaults.standard.integer(forKey: FpsUserDefaultsKey)
        updateFpsSetting()
    }

    override func viewDidLoad() {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return }
        self.dataContext = appDelegate.persistentContainer.newBackgroundContext()
        self.renderer = CameraRenderer(rgbLayer: rgbView.layer, depthLayer: depthView.layer)

        depthView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        rgbView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        
        setViewProperties()
        session.delegate = self

        recordButton.setCallback { (recording: Bool) in
            self.toggleRecording(recording)
        }
        fpsButton.layer.masksToBounds = true
        fpsButton.layer.cornerRadius = 12.0
        
        imuOperationQueue.qualityOfService = .userInitiated

        speedLabel.translatesAutoresizingMaskIntoConstraints = false
        speedLabel.text = "  너무 빠름 — 천천히  "
        speedLabel.font = UIFont.systemFont(ofSize: 17, weight: .bold)
        speedLabel.textColor = .white
        speedLabel.backgroundColor = UIColor.systemRed.withAlphaComponent(0.85)
        speedLabel.layer.cornerRadius = 8
        speedLabel.layer.masksToBounds = true
        speedLabel.isHidden = true
        view.addSubview(speedLabel)
        NSLayoutConstraint.activate([
            speedLabel.centerXAnchor.constraint(equalTo: rgbView.centerXAnchor),
            speedLabel.bottomAnchor.constraint(equalTo: rgbView.bottomAnchor, constant: -14),
            speedLabel.heightAnchor.constraint(equalToConstant: 34)
        ])

        infoLabel.translatesAutoresizingMaskIntoConstraints = false
        infoLabel.font = UIFont.monospacedDigitSystemFont(ofSize: 14, weight: .semibold)
        infoLabel.textColor = .white
        infoLabel.backgroundColor = UIColor.black.withAlphaComponent(0.5)
        infoLabel.layer.cornerRadius = 6
        infoLabel.layer.masksToBounds = true
        infoLabel.isHidden = true
        view.addSubview(infoLabel)
        NSLayoutConstraint.activate([
            infoLabel.centerXAnchor.constraint(equalTo: rgbView.centerXAnchor),
            infoLabel.topAnchor.constraint(equalTo: rgbView.topAnchor, constant: 10),
            infoLabel.heightAnchor.constraint(equalToConstant: 26)
        ])
    }

    private func showWarning(_ text: String?, _ color: UIColor = .systemRed) {
        guard let text = text else {
            speedLabel.isHidden = true
            return
        }
        speedLabel.text = "  \(text)  "
        speedLabel.backgroundColor = color.withAlphaComponent(0.85)
        speedLabel.isHidden = false
    }

    private static func trackingText(_ state: ARCamera.TrackingState) -> String? {
        switch state {
        case .normal: return nil
        case .notAvailable: return "위치 추적 안 됨"
        case .limited(let reason):
            switch reason {
            case .initializing: return "위치 잡는 중…"
            case .excessiveMotion: return "너무 빨리 움직임"
            case .insufficientFeatures: return "어둡거나 무늬가 없음 — 다른 곳을 비출 것"
            case .relocalizing: return "위치를 다시 찾는 중"
            @unknown default: return "위치 추적이 불안정함"
            }
        }
    }

    /// 화면 안내: 아래쪽 경고(빠름 > 되돌아옴 > 위치 추적) · 위쪽 정보(가만히 1초 · 걸은 거리 · 5분 넘음)
    private func updateGuidance(_ frame: ARFrame, position: simd_float3, tracking: Bool) {
        let recording = startedRecording != nil
        if recording {
            guide.update(position: position, timestamp: frame.timestamp, tracking: tracking)
        }
        guideFrames += 1
        if guideFrames % 6 != 0 { return }                  // 화면 글자는 초당 10번만 고침
        if recording && speed > RecordSessionViewController.warnSpeed {
            showWarning("너무 빠름 — 천천히", .systemRed)
        } else if recording && guide.revisiting {
            showWarning("되돌아옴 — 두 겹으로 찍힐 수 있음", .systemOrange)
        } else if let text = RecordSessionViewController.trackingText(frame.camera.trackingState) {
            showWarning(text, .darkGray)
        } else if let text = sceneNote {
            showWarning(text, .darkGray)
        } else {
            showWarning(nil)
        }
        if recording {
            let text: String
            if guide.elapsed < Scan2SimGuide.holdSeconds {
                text = "1초 가만히"
            } else if guide.elapsed > Scan2SimGuide.maxSeconds {
                text = String(format: "걸은 거리 %.1f m · 5분 넘음 — 나눠 찍기", guide.distance)
            } else if guide.distance < Scan2SimGuide.minDistance {
                text = String(format: "걸은 거리 %.1f m (5 m 넘게)", guide.distance)
            } else {
                text = String(format: "걸은 거리 %.1f m", guide.distance)
            }
            infoLabel.text = "  \(text)  "
        }
        infoLabel.isHidden = !recording
    }

    /// 프레임 사이 카메라 이동으로 빠르기를 잼. 추적이 정상이 아닐 때 · 자세가 튄 때(한 프레임에 0.5 m 넘게)는 건너뜀
    private func updateSpeed(_ frame: ARFrame) {
        let c = frame.camera.transform.columns.3
        let p = simd_float3(c.x, c.y, c.z)
        var tracking = false
        if case .normal = frame.camera.trackingState { tracking = true }
        defer {
            lastPosition = p
            lastTimestamp = frame.timestamp
            updateGuidance(frame, position: p, tracking: tracking)
        }
        guard tracking, let last = lastPosition else { return }
        let dt = Float(frame.timestamp - lastTimestamp)
        let d = simd_distance(p, last)
        if dt <= 0 || dt > 0.5 || d > 0.5 { return }
        speed += (d / dt - speed) * 0.05
        if startedRecording != nil {
            recordedFrames += 1
            if speed > RecordSessionViewController.warnSpeed { fastFrames += 1 }
        }
    }

    override func viewDidDisappear(_ animated: Bool) {
        session.pause();
    }

    override func viewWillDisappear(_ animated: Bool) {
        updateLabelTimer?.invalidate()
        datasetEncoder = nil
        coverage?.stop()
        Scan2SimExposureLock.unlock()                           // scan2sim: 화면을 떠나면 자동 노출 · 화이트밸런스로 되돌림 (이미 풀었으면 아무 일 없음)
    }

    override func viewDidAppear(_ animated: Bool) {
        startSession()
    }

    private func startSession() {
        let config = ARWorldTrackingConfiguration()
        arConfiguration = config
        if !ARWorldTrackingConfiguration.isSupported {
            print("AR is not supported.")
            unsupported = true
        } else {
            if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                config.frameSemantics.insert(.sceneDepth)
            } else {
                // scan2sim: 라이다가 없는 기기 — 깊이 없이 색 영상 · 자세만 기록 (depth/ · confidence/ 는 빈 폴더)
                hasDepth = false
                renderer?.renderMode = RenderMode.rgb
                rgbView.isHidden = false
                depthView.isHidden = true
                showNoDepthNotice()
            }
            // scan2sim: 덜 찍힌 곳 표시 (설정에서 켰을 때만). 메시는 라이다 기기에서만 나옴
            if Scan2SimCoverage.wanted {
                if Scan2SimCoverage.meshSupported {
                    config.sceneReconstruction = ARWorldTrackingConfiguration.supportsSceneReconstruction(.meshWithClassification) ? .meshWithClassification : .mesh
                }
                attachCoverage()
            }
            Scan2SimLog.write("덜 찍힌 곳 표시: 켬 \(Scan2SimCoverage.wanted) · 메시 지원 \(Scan2SimCoverage.meshSupported)")
            let f = config.videoFormat
            Scan2SimLog.write("촬영 화면: 깊이 \(hasDepth) · 영상 \(Int(f.imageResolution.width))x\(Int(f.imageResolution.height))@\(f.framesPerSecond) · 카메라 \(f.captureDeviceType.rawValue) · 권한 \(AVCaptureDevice.authorizationStatus(for: .video).rawValue)")
            session.run(config)
        }
    }

    private func attachCoverage() {
        if coverage != nil {
            coverage?.start()
            return
        }
        let c = Scan2SimCoverage(session: session)
        view.insertSubview(c.view, aboveSubview: rgbView)       // 색 · 깊이 보기 위, 버튼 아래
        NSLayoutConstraint.activate([
            c.view.topAnchor.constraint(equalTo: rgbView.topAnchor),
            c.view.bottomAnchor.constraint(equalTo: rgbView.bottomAnchor),
            c.view.leadingAnchor.constraint(equalTo: rgbView.leadingAnchor),
            c.view.trailingAnchor.constraint(equalTo: rgbView.trailingAnchor)
        ])
        c.start()
        coverage = c
    }

    // scan2sim: 진단 — 세션이 실패 · 끊김 · 추적 상태가 바뀔 때와 1초마다 화면 밝기를 적음
    func session(_ session: ARSession, didFailWithError error: Error) {
        Scan2SimLog.write("세션 실패: \(error.localizedDescription) (\((error as NSError).domain) \((error as NSError).code))")
    }

    func sessionWasInterrupted(_ session: ARSession) {
        Scan2SimLog.write("세션 끊김")
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        Scan2SimLog.write("세션 끊김 끝")
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        Scan2SimLog.write("추적 상태: \(camera.trackingState)")
    }

    private var diagFrames = 0
    private func logBrightness(_ frame: ARFrame) {
        diagFrames += 1
        if diagFrames % 12 != 1 { return }                  // 초당 5번 — 화면 안내용. 기록은 1초에 한 번
        let buf = frame.capturedImage
        CVPixelBufferLockBaseAddress(buf, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buf, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buf, 0) else {
            Scan2SimLog.write("프레임 \(diagFrames): 밝기 면을 읽지 못함")
            return
        }
        let w = CVPixelBufferGetWidthOfPlane(buf, 0), h = CVPixelBufferGetHeightOfPlane(buf, 0), row = CVPixelBufferGetBytesPerRowOfPlane(buf, 0)
        let p = base.assumingMemoryBound(to: UInt8.self)
        var sum = 0, n = 0, top = 0
        for y in stride(from: 0, to: h, by: 16) {
            for x in stride(from: 0, to: w, by: 16) {
                let v = Int(p[y * row + x])
                sum += v
                n += 1
                top = max(top, v)
            }
        }
        let mean = n > 0 ? sum / n : -1
        let features = frame.rawFeaturePoints?.points.count ?? 0
        // scan2sim: ARKit 은 카메라를 가려도 몇 초 동안 "정상"이라고 함(관성 센서로 버팀) — 화면 자체를 보고 먼저 알림
        if mean >= 0 && mean < RecordSessionViewController.darkMean {
            sceneNote = "카메라가 가려졌거나 너무 어두움"
        } else {
            // 특징점 수로 "무늬 적음"을 알리던 것은 뺌 — 17 Pro Max 실측(12.05): 가만히 있거나 천천히 움직이면
            // 추적이 정상인데도 3~4개로 떨어져 134초 중 44초가 20개 아래. 무늬 부족은 ARKit 의 insufficientFeatures 로만 알림
            sceneNote = nil
        }
        if diagFrames % 60 != 1 { return }
        Scan2SimLog.write("프레임 \(diagFrames): 밝기 평균 \(mean) · 특징점 \(features) · 최대 \(top) · \(w)x\(h) · 형식 \(CVPixelBufferGetPixelFormatType(buf)) · 추적 \(frame.camera.trackingState) · 빠르기 \(String(format: "%.2f", speed)) m/s\(coverage.map { " · " + $0.summary } ?? "")")
    }

    private func showNoDepthNotice() {
        if noDepthNoticeShown { return }
        noDepthNoticeShown = true
        let alert = UIAlertController(title: "깊이 없이 촬영",
            message: "이 기기에는 라이다가 없어 색 영상과 자세만 기록합니다. depth/ · confidence/ 가 비어 있어 서버에서 맵을 만들 수 없고, 촬영 · 올리기 흐름을 시험하는 용도입니다.",
            preferredStyle: .alert)
        alert.addAction(UIAlertAction(title: "확인", style: .default))
        self.present(alert, animated: true)
    }
    
    private func startRawIMU() {
        if self.motionManager.isAccelerometerAvailable {
            self.motionManager.accelerometerUpdateInterval = 1.0 / 1200.0 // Set update rate
            self.motionManager.startAccelerometerUpdates(to: imuOperationQueue) { (data, error) in
                guard let data = data else {
                    if let error = error {
                        print("Error retrieving accelerometer data: \(error.localizedDescription)")
                    }
                    return
                }
                self.datasetEncoder?.addRawAccelerometer(data: data)
            }
        } else {
            print("Accelerometer not available on this device.")
        }

        if self.motionManager.isGyroAvailable {
            self.motionManager.gyroUpdateInterval = 1.0 / 1200.0 // Set update rate
            self.motionManager.startGyroUpdates(to: imuOperationQueue) { (data, error) in
                guard let data = data else {
                    if let error = error {
                        print("Error retrieving gyroscope data: \(error.localizedDescription)")
                    }
                    return
                }
                self.datasetEncoder?.addRawGyroscope(data: data)
            }
        } else {
            print("Gyroscope not available on this device.")
        }
    }

    private func stopRawIMU() {
        if self.motionManager.isAccelerometerActive {
            self.motionManager.stopAccelerometerUpdates()
            print("Stopped accelerometer updates.")
        }
        if self.motionManager.isGyroActive {
            self.motionManager.stopGyroUpdates()
            print("Stopped gyroscope updates.")
        }
    }
    
    private func toggleRecording(_ recording: Bool) {
        if unsupported {
            showUnsupportedAlert()
            return
        }
        if recording && self.startedRecording == nil {
            startRecording()
        } else if self.startedRecording != nil && !recording {
            stopRecording()
        } else {
            print("This should not happen. We are either not recording and want to stop, or we are recording and want to start.")
        }
    }

    private func startRecording() {
        // scan2sim: 녹화를 시작하는 순간 노출 · 화이트밸런스를 고정 — 화면을 연 뒤 미리보기에서 자동 노출이 이미 맞춰진 값으로,
        // 사용자가 비추고 있는 곳에 맞게 잡힘. 처음 1초는 서버 엔진이 버리므로 그 사이 값이 흔들려도 상관없음. 실패해도 녹화는 계속
        if Scan2SimExposureLock.wanted {
            Scan2SimExposureLock.lock()
        } else {
            Scan2SimLog.write("밝기 · 색 고정: 설정이 꺼져 있음")
        }
        self.startedRecording = Date()
        updateTime()
        updateLabelTimer = Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { _ in
            self.updateTime()
        }
        datasetEncoder = DatasetEncoder(arConfiguration: arConfiguration!, fpsDivider: FpsDividers[chosenFpsSetting])
        coverage?.reset()
        fastFrames = 0
        recordedFrames = 0
        guide.reset()
        startRawIMU()
    }

    private func stopRecording() {
        guard let started = self.startedRecording else {
            print("Hasn't started recording. Something is wrong.")
            return
        }
        startedRecording = nil
        Scan2SimExposureLock.unlock()                           // scan2sim: 녹화가 끝나면 자동 노출 · 화이트밸런스로 되돌림
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        speedLabel.isHidden = true
        infoLabel.isHidden = true
        Scan2SimLog.write("녹화 끝: \(recordedFrames)프레임 중 초속 \(RecordSessionViewController.warnSpeed) m 넘은 것 \(fastFrames) · 걸은 거리 \(String(format: "%.1f", guide.distance)) m · 되돌아옴 \(guide.revisitCount)번 · 저장이 밀려 버린 프레임 \(datasetEncoder?.droppedFrames ?? -1)")
        // Stop IMU updates
        stopRawIMU()
        datasetEncoder?.wrapUp()
        if let encoder = datasetEncoder {
            switch encoder.status {
                case .allGood:
                    saveRecording(started, encoder)
                case .videoEncodingError:
                    showError()
                case .directoryCreationError:
                    showError()
            }
        } else {
            print("No dataset encoder. Something is wrong.")
        }
        self.dismissFunction?()
    }

    private func saveRecording(_ started: Date, _ encoder: DatasetEncoder) {
        let sessionCount = countSessions()
        
        let duration = Date().timeIntervalSince(started)
        let entity = NSEntityDescription.entity(forEntityName: "Recording", in: self.dataContext)!
        let recording: Recording = Recording(entity: entity, insertInto: self.dataContext)
        recording.setValue(datasetEncoder!.id, forKey: "id")
        recording.setValue(duration, forKey: "duration")
        recording.setValue(started, forKey: "createdAt")
        recording.setValue("Recording \(sessionCount)", forKey: "name")
        recording.setValue(datasetEncoder!.rgbFilePath.relativeString, forKey: "rgbFilePath")
        recording.setValue(datasetEncoder!.depthFilePath.relativeString, forKey: "depthFilePath")
        do {
            try self.dataContext.save()
        } catch let error as NSError {
            print("Could not save recording. \(error), \(error.userInfo)")
        }
    }

    private func showError() {
        let controller = UIAlertController(title: "Error",
            message: "Something went wrong when encoding video. This should not have happened. You might want to file a bug report.",
            preferredStyle: .alert)
        controller.addAction(UIAlertAction(title: NSLocalizedString("OK", comment: "Default Action"), style: .default, handler: { _ in
            self.dismiss(animated: true, completion: nil)
        }))
        self.present(controller, animated: true, completion: nil)
    }

    private func updateTime() {
        guard let started = self.startedRecording else { return }
        let seconds = Date().timeIntervalSince(started)
        let minutes: Int = Int(floor(seconds / 60).truncatingRemainder(dividingBy: 60))
        let hours: Int = Int(floor(seconds / 3600))
        let roundSeconds: Int = Int(floor(seconds.truncatingRemainder(dividingBy: 60)))
        self.timeLabel.text = String(format: "%02d:%02d:%02d", hours, minutes, roundSeconds)
    }

    @objc func viewTapped() {
        if let c = coverage {
            // 표시를 켠 동안: 누를 때마다 (카메라 + 파란 표시) ↔ 깊이 보기
            c.view.isHidden.toggle()
            renderer!.renderMode = hasDepth ? RenderMode.depth : RenderMode.rgb
            depthView.isHidden = !hasDepth
            rgbView.isHidden = hasDepth
            return
        }
        if !hasDepth { return }
        switch renderer!.renderMode {
            case .depth:
                renderer!.renderMode = RenderMode.rgb
                rgbView.isHidden = false
                depthView.isHidden = true
            case .rgb:
                renderer!.renderMode = RenderMode.depth
                depthView.isHidden = false
                rgbView.isHidden = true
        }
    }
    
    @IBAction func fpsButtonTapped() {
        chosenFpsSetting = (chosenFpsSetting + 1) % AvailableFpsSettings.count
        updateFpsSetting()
        UserDefaults.standard.set(chosenFpsSetting, forKey: FpsUserDefaultsKey)
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        if coverage == nil || coverage!.view.isHidden {
            self.renderer!.render(frame: frame)                 // 표시 보기가 카메라를 직접 그리는 동안은 건너뜀
        }
        updateSpeed(frame)
        coverage?.feed(frame, recording: startedRecording != nil, speed: speed)
        logBrightness(frame)
        if startedRecording != nil {
            if let encoder = datasetEncoder {
                encoder.add(frame: frame)
            } else {
                print("There is no video encoder. That can't be good.")
            }
        }
    }

    private func setViewProperties() {
        self.view.backgroundColor = UIColor(named: "BackgroundColor")
    }
    
    private func updateFpsSetting() {
        let fps = AvailableFpsSettings[chosenFpsSetting]
        let buttonLabel: String = "\(fps) fps"
        fpsButton.setTitle(buttonLabel, for: UIControl.State.normal)
    }
    
    private func showUnsupportedAlert() {
        let alert = UIAlertController(title: "Unsupported device", message: "This device doesn't seem to have the required level of ARKit support.", preferredStyle: .alert)
        alert.addAction(UIAlertAction(title: "OK", style: .default, handler: { _ in
            self.dismissFunction?()
        }))
        self.present(alert, animated: true)
    }
    
    private func countSessions() -> Int {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return 0 }
        let request = NSFetchRequest<NSManagedObject>(entityName: "Recording")
        do {
            let fetched: [NSManagedObject] = try appDelegate.persistentContainer.viewContext.fetch(request)
            return fetched.count
        } catch let error {
            print("Could not fetch sessions for counting. \(error.localizedDescription)")
        }
        return 0
    }
}
