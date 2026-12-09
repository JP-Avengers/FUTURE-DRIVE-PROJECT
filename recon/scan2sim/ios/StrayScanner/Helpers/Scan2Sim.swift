//
//  Scan2Sim.swift
//  StrayScanner
//
//  scan2sim 서버 연동 (FUTURE-DRIVE 팀 추가분).
//  촬영 폴더를 zip 으로 묶어 조각으로 올리고, 진행 · 결과는 서버의 웹 화면을 앱 안에서 보여 줌.
//  서버 계약: POST /api/jobs {name, size} → PUT /api/jobs/<id>/chunk?offset=<n> → POST /api/jobs/<id>/start
//  접속 코드는 X-Code 헤더. 촬영본의 형식(rgb.mp4 · odometry.csv · camera_matrix.csv · depth/ · confidence/)은 건드리지 않음.
//

import SwiftUI
import WebKit

// MARK: - 설정 값

enum Scan2SimStore {
    static let serverKey = "scan2sim.server"
    static let codeKey = "scan2sim.code"
    private static let jobsKey = "scan2sim.jobs"

    static var server: String { UserDefaults.standard.string(forKey: serverKey) ?? "" }
    static var code: String { UserDefaults.standard.string(forKey: codeKey) ?? "" }

    /// 입력한 주소 → 서버 맨 위 주소 (경로 · ?code= · #… 는 뗌). 읽을 수 없으면 nil
    static func baseURL(_ text: String) -> URL? {
        var t = text.trimmingCharacters(in: .whitespacesAndNewlines)
        if t.isEmpty { return nil }
        if !t.contains("://") { t = "https://" + t }
        guard let c = URLComponents(string: t), let scheme = c.scheme?.lowercased(), ["http", "https"].contains(scheme),
              let host = c.host, !host.isEmpty else { return nil }
        var out = URLComponents()
        out.scheme = scheme
        out.host = host
        out.port = c.port
        return out.url
    }

    /// QR 주소를 통째로 붙여 넣었을 때 그 안의 ?code= 값
    static func codeIn(_ text: String) -> String? {
        let t = text.trimmingCharacters(in: .whitespacesAndNewlines)
        return URLComponents(string: t)?.queryItems?.first(where: { $0.name == "code" })?.value
    }

    /// 촬영본마다 마지막으로 올린 작업 번호
    static func jobId(for key: String?) -> String? {
        guard let key = key else { return nil }
        return (UserDefaults.standard.dictionary(forKey: jobsKey) as? [String: String])?[key]
    }

    static func setJobId(_ id: String, for key: String?) {
        guard let key = key else { return }
        var all = (UserDefaults.standard.dictionary(forKey: jobsKey) as? [String: String]) ?? [:]
        all[key] = id
        UserDefaults.standard.set(all, forKey: jobsKey)
    }
}

// MARK: - 서버 호출

struct Scan2SimError: LocalizedError {
    let message: String
    var errorDescription: String? { message }
}

struct Scan2SimClient {
    static let chunk = 8 * 1024 * 1024          // 웹 화면과 같은 조각 크기 (터널의 요청 크기 상한 아래)
    static let retries = 8

    let base: URL
    let code: String

    private static let session: URLSession = {
        let c = URLSessionConfiguration.ephemeral
        c.timeoutIntervalForRequest = 120
        c.timeoutIntervalForResource = 600
        return URLSession(configuration: c)
    }()

    func call(_ method: String, _ path: String, query: [URLQueryItem] = [], json: [String: Any]? = nil, body: Data? = nil) async throws -> (status: Int, json: [String: Any]) {
        var c = URLComponents(url: base.appendingPathComponent(path), resolvingAgainstBaseURL: false)!
        if !query.isEmpty { c.queryItems = query }
        var r = URLRequest(url: c.url!)
        r.httpMethod = method
        if !code.isEmpty { r.setValue(code, forHTTPHeaderField: "X-Code") }
        var payload = body
        if let json = json {
            payload = try JSONSerialization.data(withJSONObject: json)
            r.setValue("application/json", forHTTPHeaderField: "Content-Type")
        } else if body != nil {
            r.setValue("application/octet-stream", forHTTPHeaderField: "Content-Type")
        }
        let data: Data
        let resp: URLResponse
        if let payload = payload {
            (data, resp) = try await Scan2SimClient.session.upload(for: r, from: payload)
        } else {
            (data, resp) = try await Scan2SimClient.session.data(for: r)
        }
        let status = (resp as? HTTPURLResponse)?.statusCode ?? 0
        let obj = ((try? JSONSerialization.jsonObject(with: data)) as? [String: Any]) ?? [:]
        return (status, obj)
    }

    static func message(_ status: Int, _ json: [String: Any]) -> String {
        if let e = json["error"] as? String, !e.isEmpty { return e }
        switch status {
        case 401: return "접속 코드가 맞지 않음"
        case 404: return "서버에서 그 주소를 찾지 못함 — 서버 주소를 확인할 것"
        case 0: return "서버가 답하지 않음"
        default: return "서버가 \(status) 로 답함"
        }
    }
}

enum Scan2SimZip {
    /// 촬영 폴더 하나를 통째로 zip 으로 묶음 (zip 안 맨 위가 그 폴더 — 서버가 받는 모양)
    static func make(_ directory: URL) async throws -> URL {
        let dst = FileManager.default.temporaryDirectory.appendingPathComponent(directory.lastPathComponent + ".zip")
        try? FileManager.default.removeItem(at: dst)
        return try await withCheckedThrowingContinuation { cont in
            DispatchQueue.global(qos: .userInitiated).async {
                var coordError: NSError?
                var copyError: Error?
                NSFileCoordinator().coordinate(readingItemAt: directory, options: [.forUploading], error: &coordError) { zipURL in
                    do {
                        try FileManager.default.copyItem(at: zipURL, to: dst)
                    } catch {
                        copyError = error
                    }
                }
                if let e = (coordError as Error?) ?? copyError {
                    cont.resume(throwing: e)
                } else {
                    cont.resume(returning: dst)
                }
            }
        }
    }
}

// MARK: - 올리기

@MainActor
final class Scan2SimUploader: ObservableObject {
    enum Phase: Equatable {
        case idle
        case zipping
        case uploading
        case starting
        case done(String)
        case failed(String)
    }

    @Published var phase: Phase = .idle
    @Published var sent: Int64 = 0
    @Published var total: Int64 = 0
    private var task: Task<Void, Never>?

    var busy: Bool { phase == .zipping || phase == .uploading || phase == .starting }

    func start(directory: URL, recordingKey: String?, base: URL, code: String) {
        if busy { return }
        phase = .zipping
        sent = 0
        total = 0
        UIApplication.shared.isIdleTimerDisabled = true      // 올리는 동안 화면이 꺼져 멈추지 않게
        task = Task {
            do {
                let jid = try await self.run(directory: directory, recordingKey: recordingKey, client: Scan2SimClient(base: base, code: code))
                self.phase = .done(jid)
            } catch is CancellationError {
                self.phase = .idle
            } catch {
                self.phase = .failed(error.localizedDescription)
            }
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    func cancel() {
        task?.cancel()
    }

    private func run(directory: URL, recordingKey: String?, client: Scan2SimClient) async throws -> String {
        let zip = try await Scan2SimZip.make(directory)
        defer { try? FileManager.default.removeItem(at: zip) }
        let size = ((try FileManager.default.attributesOfItem(atPath: zip.path)[.size]) as? NSNumber)?.int64Value ?? 0
        total = size
        phase = .uploading

        let made = try await client.call("POST", "api/jobs", json: ["name": zip.lastPathComponent, "size": size])
        guard made.status == 200, let jid = made.json["id"] as? String else {
            throw Scan2SimError(message: Scan2SimClient.message(made.status, made.json))
        }

        let fh = try FileHandle(forReadingFrom: zip)
        defer { try? fh.close() }
        var off: Int64 = 0
        var fails = 0
        while off < size {
            try Task.checkCancellation()
            try fh.seek(toOffset: UInt64(off))
            let data = try fh.read(upToCount: Scan2SimClient.chunk) ?? Data()
            var wait = false
            do {
                let r = try await client.call("PUT", "api/jobs/\(jid)/chunk", query: [URLQueryItem(name: "offset", value: String(off))], body: data)
                let got = (r.json["received"] as? NSNumber)?.int64Value
                if r.status == 200, let got = got {
                    off = got
                    fails = 0
                } else if r.status == 409, let got = got, fails < Scan2SimClient.retries {
                    off = got                                   // 서버가 받은 데까지로 맞춰 이어 보냄
                    fails += 1
                } else if [400, 401, 404, 409, 429].contains(r.status) || fails >= Scan2SimClient.retries {
                    throw Scan2SimError(message: Scan2SimClient.message(r.status, r.json))
                } else {
                    fails += 1
                    wait = true
                }
            } catch let e as URLError {
                if e.code == .cancelled { throw CancellationError() }
                if fails >= Scan2SimClient.retries {
                    throw Scan2SimError(message: "서버에 닿지 않음 — \(e.localizedDescription)")
                }
                fails += 1
                wait = true
            }
            sent = off
            if wait {
                try await Task.sleep(nanoseconds: UInt64(min(fails * 2, 15)) * 1_000_000_000)
            }
        }

        phase = .starting
        let started = try await client.call("POST", "api/jobs/\(jid)/start")
        Scan2SimStore.setJobId(jid, for: recordingKey)          // 입력 검사에 걸린 작업도 서버에 남아 있어 웹 화면에서 이유를 볼 수 있음
        guard started.status == 200 else {
            throw Scan2SimError(message: Scan2SimClient.message(started.status, started.json))
        }
        return jid
    }
}

// MARK: - 화면: 서버 주소 · 접속 코드

struct Scan2SimServerFields: View {
    @Binding var server: String
    @Binding var code: String

    var body: some View {
        Section(header: Text("서버"),
                footer: Text("서버를 다시 켜면 터널 주소가 바뀝니다. QR 의 주소를 통째로 붙여 넣으면 접속 코드도 같이 채워집니다.")) {
            TextField("https://….trycloudflare.com", text: $server)
                .keyboardType(.URL)
                .textInputAutocapitalization(.never)
                .disableAutocorrection(true)
                .onChange(of: server) { v in
                    if let c = Scan2SimStore.codeIn(v), let b = Scan2SimStore.baseURL(v) {
                        code = c
                        server = b.absoluteString
                    }
                }
            SecureField("접속 코드", text: $code)
                .textInputAutocapitalization(.never)
                .disableAutocorrection(true)
        }
    }
}

struct Scan2SimSettingsView: View {
    @AppStorage(Scan2SimStore.serverKey) private var server = ""
    @AppStorage(Scan2SimStore.codeKey) private var code = ""
    @State private var checking = false
    @State private var checkResult = ""
    @State private var showingWeb = false
    @AppStorage(Scan2SimCoverage.enabledKey) private var coverage = false
    @AppStorage(Scan2SimExposureLock.enabledKey) private var lockExposure = true
    @Environment(\.presentationMode) var presentationMode: Binding<PresentationMode>

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("촬영 화면"),
                        footer: Text(Scan2SimCoverage.meshSupported
                                     ? "켜면 아직 덜 찍힌 곳이 파랗게 보입니다. 녹화하면서 파란 곳이 사라지게 찍으세요. 저장되는 파일은 바뀌지 않습니다."
                                     : "이 기기에는 라이다가 없어 파란 표시가 나오지 않습니다.")) {
                    Toggle("덜 찍힌 곳 파랗게 표시", isOn: $coverage)
                }
                Section(footer: Text("켜면 녹화하는 동안 카메라의 밝기(노출)와 색(화이트밸런스)이 자동으로 바뀌지 않고, 녹화를 시작한 순간의 값으로 고정됩니다. 3D 지도의 색이 얼룩지는 것을 줄입니다. 밝은 곳에서 어두운 곳으로 가면 영상이 어둡게 찍힐 수 있습니다. iOS 16 이상이며 저장되는 파일은 바뀌지 않습니다.")) {
                    Toggle("녹화 중 밝기 · 색 고정", isOn: $lockExposure)
                }
                Scan2SimServerFields(server: $server, code: $code)
                Section {
                    Button(action: check) {
                        HStack {
                            Text("연결 확인")
                            if checking { Spacer(); ProgressView() }
                        }
                    }
                    .disabled(checking || Scan2SimStore.baseURL(server) == nil)
                    if !checkResult.isEmpty {
                        Text(checkResult).font(.footnote)
                    }
                }
                Section {
                    Button("웹 화면 열기") { showingWeb = true }
                        .disabled(Scan2SimStore.baseURL(server) == nil)
                }
            }
            .navigationBarTitle("scan2sim 설정", displayMode: .inline)
            .navigationBarItems(trailing: Button("닫기") { presentationMode.wrappedValue.dismiss() })
        }
        .fullScreenCover(isPresented: $showingWeb) {
            Scan2SimWebScreen(jobId: nil)
        }
    }

    private func check() {
        guard let base = Scan2SimStore.baseURL(server) else { return }
        checking = true
        checkResult = ""
        let client = Scan2SimClient(base: base, code: code)
        Task {
            var text: String
            do {
                let r = try await client.call("GET", "api/health")
                if r.status == 200, r.json["ok"] as? Bool == true {
                    let waiting = (r.json["queue_length"] as? NSNumber)?.intValue ?? 0
                    let free = (r.json["free_gb"] as? NSNumber)?.doubleValue ?? 0
                    text = String(format: "연결됨 — 기다리는 작업 %d건 · 디스크 여유 %.1f GB", waiting, free)
                } else {
                    text = Scan2SimClient.message(r.status, r.json)
                }
            } catch {
                text = "서버에 닿지 않음 — \(error.localizedDescription)"
            }
            await MainActor.run {
                checkResult = text
                checking = false
            }
        }
    }
}

// MARK: - 화면: 올리기

struct Scan2SimUploadView: View {
    let directory: URL?
    let recordingKey: String?

    @AppStorage(Scan2SimStore.serverKey) private var server = ""
    @AppStorage(Scan2SimStore.codeKey) private var code = ""
    @StateObject private var uploader = Scan2SimUploader()
    @State private var webJob: Scan2SimJobRef?
    @State private var precheck: Scan2SimPrecheck?
    @Environment(\.presentationMode) var presentationMode: Binding<PresentationMode>

    var body: some View {
        NavigationView {
            Form {
                Scan2SimServerFields(server: $server, code: $code)
                Section(header: Text("올리기 전 검사")) {
                    if let check = precheck {
                        Text(check.summary).font(.footnote)
                        ForEach(check.errors, id: \.self) { Text($0).foregroundColor(.red) }
                        ForEach(check.warnings, id: \.self) { Text($0).foregroundColor(.orange) }
                        if check.errors.isEmpty && check.warnings.isEmpty {
                            Text("문제 없음").foregroundColor(.green)
                        }
                    } else {
                        HStack { ProgressView(); Text("촬영본을 살피는 중…").padding(.leading, 8) }
                    }
                }
                Section(footer: Text("올리는 동안 이 화면을 열어 두세요. 앱이 뒤로 가면 전송이 멈춥니다.")) {
                    progress
                }
                if !uploader.busy, let old = Scan2SimStore.jobId(for: recordingKey) {
                    Section(header: Text("앞서 올린 작업")) {
                        Button("결과 보기 (\(old))") { open(old) }
                    }
                }
            }
            .navigationBarTitle("서버로 올리기", displayMode: .inline)
            .navigationBarItems(trailing: Button(uploader.busy ? "취소" : "닫기") {
                if uploader.busy {
                    uploader.cancel()
                } else {
                    presentationMode.wrappedValue.dismiss()
                }
            })
        }
        .interactiveDismissDisabled(uploader.busy)
        .task {
            guard let directory = directory, precheck == nil else { return }
            precheck = await Task.detached(priority: .userInitiated) { Scan2SimPrecheck.run(directory) }.value
        }
        .onChange(of: uploader.phase) { phase in
            if case .done(let jid) = phase { open(jid) }
        }
        .fullScreenCover(item: $webJob) { job in
            Scan2SimWebScreen(jobId: job.id)              // 열 작업 번호를 화면과 함께 넘김 (따로 둔 상태 값은 열릴 때 비어 있을 수 있음)
        }
    }

    @ViewBuilder private var progress: some View {
        switch uploader.phase {
        case .idle:
            uploadButton
        case .failed(let message):
            Text(message).foregroundColor(.red)
            uploadButton
        case .zipping:
            HStack { ProgressView(); Text("촬영본을 묶는 중…").padding(.leading, 8) }
        case .uploading:
            ProgressView(value: Double(uploader.sent), total: Double(max(uploader.total, 1)))
            Text(String(format: "%.1f / %.1f MB", Double(uploader.sent) / 1_048_576, Double(uploader.total) / 1_048_576))
                .font(.footnote)
        case .starting:
            HStack { ProgressView(); Text("서버에 처리 시작을 알리는 중…").padding(.leading, 8) }
        case .done(let jid):
            Text("올림 — 작업 \(jid)")
            Button("진행 · 결과 보기") { open(jid) }
        }
    }

    private var uploadButton: some View {
        Button((precheck?.errors.isEmpty ?? true) ? "서버로 올리기" : "그래도 올리기 (서버가 거절할 수 있음)") {
            guard let directory = directory, let base = Scan2SimStore.baseURL(server) else { return }
            uploader.start(directory: directory, recordingKey: recordingKey, base: base, code: code)
        }
        .disabled(directory == nil || Scan2SimStore.baseURL(server) == nil)
    }

    private func open(_ jid: String) {
        webJob = Scan2SimJobRef(id: jid)
    }
}

// MARK: - 화면: 서버의 웹 화면

struct Scan2SimJobRef: Identifiable {
    let id: String
}

struct Scan2SimDownloaded: Identifiable {
    let id = UUID()
    let url: URL
}

struct Scan2SimWebScreen: View {
    let jobId: String?
    @State private var downloaded: Scan2SimDownloaded?
    @Environment(\.presentationMode) var presentationMode: Binding<PresentationMode>

    var body: some View {
        NavigationView {
            Group {
                if let base = Scan2SimStore.baseURL(Scan2SimStore.server), let url = pageURL(base) {
                    Scan2SimWeb(url: url, host: base.host, code: Scan2SimStore.code) { file in
                        downloaded = Scan2SimDownloaded(url: file)
                    }
                    .edgesIgnoringSafeArea(.bottom)
                } else {
                    Text("서버 주소가 없음 — 설정에서 넣을 것")
                }
            }
            .navigationBarTitle(jobId ?? "scan2sim", displayMode: .inline)
            .navigationBarItems(trailing: Button("닫기") { presentationMode.wrappedValue.dismiss() })
        }
        .sheet(item: $downloaded) { file in
            ShareSheet(activityItems: [file.url])
        }
    }

    private func pageURL(_ base: URL) -> URL? {
        var c = URLComponents(url: base, resolvingAgainstBaseURL: false)
        c?.path = "/"
        c?.fragment = jobId                                   // 웹 화면은 #<작업 번호> 로 그 작업을 엶
        return c?.url
    }
}

struct Scan2SimWeb: UIViewRepresentable {
    let url: URL
    let host: String?
    let code: String
    let onDownload: (URL) -> Void

    func makeCoordinator() -> Coordinator {
        Coordinator(host: host, onDownload: onDownload)
    }

    func makeUIView(context: Context) -> WKWebView {
        let config = WKWebViewConfiguration()
        if !code.isEmpty, let quoted = String(data: (try? JSONEncoder().encode(code)) ?? Data(), encoding: .utf8), !quoted.isEmpty {
            // 웹 화면이 읽는 자리(sessionStorage)에 접속 코드를 넣어 줌 — 주소에 코드를 싣지 않음.
            // 다른 사이트로 가는 이동은 아래에서 막으므로 이 값은 우리 서버 화면에만 들어감.
            let js = "try{sessionStorage.setItem('scan2sim-code',\(quoted))}catch(e){}"
            config.userContentController.addUserScript(WKUserScript(source: js, injectionTime: .atDocumentStart, forMainFrameOnly: true))
        }
        let web = WKWebView(frame: .zero, configuration: config)
        web.navigationDelegate = context.coordinator
        web.load(URLRequest(url: url))
        return web
    }

    func updateUIView(_ uiView: WKWebView, context: Context) {}

    final class Coordinator: NSObject, WKNavigationDelegate, WKDownloadDelegate {
        private let host: String?
        private let onDownload: (URL) -> Void
        private var destination: URL?

        init(host: String?, onDownload: @escaping (URL) -> Void) {
            self.host = host
            self.onDownload = onDownload
        }

        func webView(_ webView: WKWebView, decidePolicyFor navigationAction: WKNavigationAction, decisionHandler: @escaping (WKNavigationActionPolicy) -> Void) {
            let top = navigationAction.targetFrame?.isMainFrame ?? true
            if top, let u = navigationAction.request.url, let h = u.host, h != host {
                decisionHandler(.cancel)                        // 다른 사이트는 앱 밖(Safari)에서
                UIApplication.shared.open(u)
                return
            }
            if navigationAction.shouldPerformDownload {
                decisionHandler(.download)
                return
            }
            if navigationAction.targetFrame == nil {            // 새 창으로 여는 링크 — 같은 화면에서 엶
                decisionHandler(.cancel)
                webView.load(navigationAction.request)
                return
            }
            decisionHandler(.allow)
        }

        func webView(_ webView: WKWebView, decidePolicyFor navigationResponse: WKNavigationResponse, decisionHandler: @escaping (WKNavigationResponsePolicy) -> Void) {
            let disposition = ((navigationResponse.response as? HTTPURLResponse)?.value(forHTTPHeaderField: "Content-Disposition") ?? "").lowercased()
            decisionHandler(disposition.hasPrefix("attachment") || !navigationResponse.canShowMIMEType ? .download : .allow)
        }

        func webView(_ webView: WKWebView, navigationAction: WKNavigationAction, didBecome download: WKDownload) {
            download.delegate = self
        }

        func webView(_ webView: WKWebView, navigationResponse: WKNavigationResponse, didBecome download: WKDownload) {
            download.delegate = self
        }

        func download(_ download: WKDownload, decideDestinationUsing response: URLResponse, suggestedFilename: String, completionHandler: @escaping (URL?) -> Void) {
            let dir = FileManager.default.temporaryDirectory.appendingPathComponent("scan2sim-dl", isDirectory: true)
            try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
            let name = (suggestedFilename as NSString).lastPathComponent
            let file = dir.appendingPathComponent(name.isEmpty ? "download" : name)
            try? FileManager.default.removeItem(at: file)
            destination = file
            completionHandler(file)
        }

        func downloadDidFinish(_ download: WKDownload) {
            guard let file = destination else { return }
            DispatchQueue.main.async { self.onDownload(file) }
        }
    }
}

// MARK: - 진단 기록

/// 폰에서 생긴 일을 Library/Caches/scan2sim_log.txt 에 적어 둠 — Mac 에서 꺼내 봄 (촬영본 폴더와 섞이지 않게 Documents 밖)
enum Scan2SimLog {
    private static let queue = DispatchQueue(label: "scan2sim.log")
    private static let url = FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask).first!.appendingPathComponent("scan2sim_log.txt")
    private static let stamp: DateFormatter = {
        let f = DateFormatter()
        f.dateFormat = "MM-dd HH:mm:ss.SSS"
        return f
    }()

    static func write(_ text: String) {
        let line = "\(stamp.string(from: Date())) \(text)\n"
        print(line, terminator: "")
        queue.async {
            guard let data = line.data(using: .utf8) else { return }
            if let h = try? FileHandle(forWritingTo: url) {
                defer { try? h.close() }
                _ = try? h.seekToEnd()
                try? h.write(contentsOf: data)
            } else {
                try? data.write(to: url)
            }
        }
    }
}
