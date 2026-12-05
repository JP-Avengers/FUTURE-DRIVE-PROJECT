//
//  DepthEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 1/24/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import CoreImage
import UIKit

class DepthEncoder {
    enum Status {
        case allGood
        case frameEncodingError
    }
    private let baseDirectory: URL
    public var status: Status = Status.allGood

    init(outDirectory: URL) {
        self.baseDirectory = outDirectory
        do {
            try FileManager.default.createDirectory(at: outDirectory.absoluteURL, withIntermediateDirectories: true, attributes: nil)
        } catch let error {
            print("Could not create folder. \(error.localizedDescription)")
            status = Status.frameEncodingError
        }
    }

    func encodeFrame(frame: CVPixelBuffer, frameNumber: Int) {
        let filename = String(format: "%06d", frameNumber)
        let encoder = self.convert(frame: frame)
        let data = encoder.fileContents()
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false).appendingPathExtension("png")
        do {
            try data?.write(to: framePath)
        } catch let error {
            print("Could not save depth image \(frameNumber). \(error.localizedDescription)")
        }
    }
    
    // scan2sim: 저장을 두 단계로 나눔 — prepare(깊이 값을 복사 · 빠름)는 프레임 순서대로, write(PNG 로 만들어 쓰기 · 느림)는 여러 줄에서.
    // 만드는 파일은 encodeFrame 과 같음 (같은 PngEncoder · 같은 이름)
    func prepare(frame: CVPixelBuffer) -> PngEncoder {
        return convert(frame: frame)
    }

    func write(_ encoder: PngEncoder, frameNumber: Int) {
        let filename = String(format: "%06d", frameNumber)
        let data = encoder.fileContents()
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false).appendingPathExtension("png")
        do {
            try data?.write(to: framePath)
        } catch let error {
            print("Could not save depth image \(frameNumber). \(error.localizedDescription)")
        }
    }

    private func convert(frame: CVPixelBuffer) -> PngEncoder {
        assert(CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_DepthFloat32)
        let height = CVPixelBufferGetHeight(frame)
        let width = CVPixelBufferGetWidth(frame)
        CVPixelBufferLockBaseAddress(frame, CVPixelBufferLockFlags.readOnly)
        let inBase = CVPixelBufferGetBaseAddress(frame)
        let inPixelData = inBase!.assumingMemoryBound(to: Float32.self)
        
        let out = PngEncoder.init(depth: inPixelData, width: Int32(width), height: Int32(height))!
        CVPixelBufferUnlockBaseAddress(frame, CVPixelBufferLockFlags(rawValue: 0))
        return out
    }
}
