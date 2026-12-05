//
//  ConfidenceEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 3/13/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import CoreImage

class ConfidenceEncoder {
    enum Status {
        case allGood
        case encodingError
    }
    private let baseDirectory: URL
    private let ciContext: CIContext
    private var previousFrame: Int = -1
    public var status: Status = Status.allGood

    init(outDirectory: URL) {
        self.baseDirectory = outDirectory
        self.ciContext = CIContext()
        do {
            try FileManager.default.createDirectory(at: outDirectory.absoluteURL, withIntermediateDirectories: true, attributes: nil)
        } catch let error {
            print("Could not create confidence folder. \(error.localizedDescription)")
            status = Status.encodingError
        }
    }

    // scan2sim: 신뢰도 그림을 따로 복사해 둠 — ARFrame 을 붙잡지 않고 나중에(다른 줄에서) PNG 로 쓸 수 있게
    static func copy(_ frame: CVPixelBuffer) -> CVPixelBuffer? {
        let w = CVPixelBufferGetWidth(frame), h = CVPixelBufferGetHeight(frame)
        var out: CVPixelBuffer?
        CVPixelBufferCreate(kCFAllocatorDefault, w, h, CVPixelBufferGetPixelFormatType(frame), nil, &out)
        guard let dst = out else { return nil }
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        CVPixelBufferLockBaseAddress(dst, [])
        defer {
            CVPixelBufferUnlockBaseAddress(dst, [])
            CVPixelBufferUnlockBaseAddress(frame, .readOnly)
        }
        guard let s = CVPixelBufferGetBaseAddress(frame), let d = CVPixelBufferGetBaseAddress(dst) else { return nil }
        let sRow = CVPixelBufferGetBytesPerRow(frame), dRow = CVPixelBufferGetBytesPerRow(dst)
        for y in 0..<h {
            memcpy(d.advanced(by: y * dRow), s.advanced(by: y * sRow), min(w, sRow, dRow))
        }
        CVBufferPropagateAttachments(frame, dst)
        return dst
    }

    /// encodeFrame 과 같은 파일을 만듦. 여러 줄에서 불러도 되게 "앞 번호와 이어지는지" 검사만 뺌
    func write(frame: CVPixelBuffer, frameNumber: Int) {
        let filename = String(format: "%06d", frameNumber)
        let image = CIImage(cvPixelBuffer: frame)
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false).appendingPathExtension("png")
        if let colorSpace = CGColorSpace(name: CGColorSpace.extendedGray) {
            do {
                try self.ciContext.writePNGRepresentation(of: image, to: framePath, format: CIFormat.L8, colorSpace: colorSpace)
            } catch let error {
                print("Could not save confidence value. \(error.localizedDescription)")
            }
        }
    }

    func encodeFrame(frame: CVPixelBuffer, frameNumber: Int) {
        if (previousFrame + 1) != frameNumber {
            print("warning: Confidence skipped a frame. \(previousFrame+1) != \(frameNumber)")
        }
        previousFrame = frameNumber
        let filename = String(format: "%06d", frameNumber)
        let image = CIImage(cvPixelBuffer: frame)
        assert(CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_OneComponent8)
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false).appendingPathExtension("png")

        if let colorSpace = CGColorSpace(name: CGColorSpace.extendedGray) {
            do {
                try self.ciContext.writePNGRepresentation(of: image, to: framePath, format: CIFormat.L8, colorSpace: colorSpace)
            } catch let error {
                print("Could not save confidence value. \(error.localizedDescription)")
            }
        }
    }
}
