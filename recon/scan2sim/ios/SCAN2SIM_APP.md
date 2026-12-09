# scan2sim 아이폰 앱 (데모)

아이폰으로 실내를 찍어 scan2sim 서버로 바로 올리는 앱입니다. 공개 소스인 **Stray Scanner**(Stray Robots, MIT)를 받아 팀에 필요한 기능을 더했습니다. 담당 D.

- 원본: <https://github.com/strayrobots/scanner> 커밋 `ec3e1dc`
- 라이선스: 원본의 `LICENSE.md`(MIT)와 소스 머리의 저작권 고지를 그대로 둡니다. 원본 설명은 `README.md` 입니다.
- 저장하는 형식(`rgb.mp4` · `odometry.csv` · `camera_matrix.csv` · `imu.csv` · `depth/` · `confidence/`)은 **원본과 같습니다.** 서버(`stray.py`)가 이 형식을 그대로 받습니다.

## 원본에서 바꾼 것

| 무엇 | 어디 | 내용 |
|---|---|---|
| 서버로 올리기 | `StrayScanner/Helpers/Scan2Sim.swift`(새 파일), `Views/SessionDetail.swift` | 촬영본 화면의 "올리기" — 촬영 폴더를 zip 으로 묶어 8 MB 조각으로 보냄(`POST /api/jobs` → `PUT …/chunk?offset=` → `POST …/start`, 접속 코드는 `X-Code` 헤더). 끊기면 서버가 받은 데부터 이어 보냄 |
| 진행 · 결과 보기 | 같은 파일 | 올린 뒤 서버의 웹 화면을 앱 안에서 그 작업(`/#<작업 번호>`)으로 엶. 내려받기는 공유 창으로 넘김. 촬영본마다 마지막 작업 번호를 기억 |
| 서버 설정 | 같은 파일, `Views/SessionList.swift` | 촬영 목록 위의 서버 아이콘 — 서버 주소 · 접속 코드 · 연결 확인. QR 주소를 통째로 붙이면 접속 코드도 채움 |
| 덜 찍힌 곳 표시 | `StrayScanner/Helpers/Scan2SimCoverage.swift`(새 파일) | 설정에서 켜면 촬영 화면 전체를 파란 반투명 막으로 덮고, 녹화 중 충분히 찍힌 곳만 라이다 메시의 면 모양대로 걷어 냄 — 파랗게 남은 곳이 더 찍을 곳. 걷힌 자리에는 그 메시를 얇은 흰 선으로 겹쳐 그림. **기본은 꺼짐** |
| 녹화 중 밝기 · 색 고정 | `Scan2SimCapture.swift` 의 `Scan2SimExposureLock`, `Controllers/RecordSessionViewController.swift`, `Scan2Sim.swift`(설정) | 설정의 "녹화 중 밝기 · 색 고정"(**기본 켜짐**, iOS 16 이상). 녹화를 누르는 순간 ARKit 이 쓰는 카메라(`configurableCaptureDeviceForPrimaryCamera`)의 노출 · 화이트밸런스를 그 값으로 고정하고, 녹화가 끝나거나 화면을 떠나면 자동으로 되돌림. 프레임마다 밝기가 0.62~1.45배로 흔들려 텍스처가 얼룩지던 것을 줄이려는 것. 고정한 노출 시간 · ISO · 화이트밸런스 게인은 진단 기록에 "밝기 · 색 고정"으로 남음. 저장하는 파일은 바뀌지 않음. **아직 빌드 · 실기기 확인 안 함** |
| 속도 경고 | `Controllers/RecordSessionViewController.swift` | 녹화 중 초속 0.8 m 를 넘으면 "너무 빠름 — 천천히" |
| 녹화 중 안내 | `StrayScanner/Helpers/Scan2SimCapture.swift`(새 파일)의 `Scan2SimGuide`, `Controllers/RecordSessionViewController.swift` | 위쪽에 "1초 가만히" → "걸은 거리 x m (5 m 넘게)" → 5분을 넘으면 "나눠 찍기". 아래쪽 경고는 너무 빠름 > 되돌아옴 > 위치 추적 상태 순으로 하나만 보임 |
| 되돌아옴 경고 | 같은 파일 | 20초 넘게 앞에 지나간 자리의 수평 1.5 m 안으로 돌아오면 알림(`stray_revisit.py` 의 조건). 제자리에 서 있는 것을 세지 않게 "그 사이 5 m 넘게 걸음" 조건을 더함(처음 20 m 로 뒀더니 복도 왕복에서 안 걸려 12.05 에 낮춤) |
| 가려짐 안내 | `Controllers/RecordSessionViewController.swift` | ARKit 은 카메라를 가려도 몇 초 동안 추적이 정상이라고 해서, 화면 밝기를 초당 5번 직접 봄 — 평균 25 아래면 "카메라가 가려졌거나 너무 어두움". 특징점 수로 "무늬 적음"을 알리던 것은 뺌(17 Pro Max 에서 가만히 있으면 추적이 정상인데도 3~4개로 떨어져 잘못 뜸) — 무늬 부족은 ARKit 이 알릴 때만 뜸 |
| 올리기 전 검사 | `Scan2SimCapture.swift` 의 `Scan2SimPrecheck`, `Scan2Sim.swift` | "올리기" 화면에서 서버 입력 검사(`stray.py`)와 같은 조건을 먼저 봄 — 필요한 파일, 100줄 · 2초, 깊이 수와 자세 수의 차이(2개까지), 4 GB. 오류가 있어도 "그래도 올리기"로 보낼 수 있음 |
| 촬영 폴더 가져오기 | `Scan2SimCapture.swift` 의 `Scan2SimImport`, `Views/SessionList.swift` | 앱의 문서 폴더에 넣은 촬영 폴더(`rgb.mp4` · `odometry.csv` 가 든 것)를 목록이 뜰 때 "가져온 촬영 <폴더 이름>"으로 등록. 다른 기기에서 찍은 촬영본을 이 앱으로 올릴 수 있음 |
| 라이다 없는 기기 | 같은 파일 | 깊이 없이 색 영상 · 자세만 기록(`depth/` · `confidence/` 는 빈 폴더). 서버는 이런 촬영본을 입력 검사에서 거절함 — 촬영 · 올리기 흐름을 시험하는 용도 |
| 깊이 · 신뢰도 저장을 여러 줄로 | `Helpers/DatasetEncoder.swift`, `DepthEncoder.swift`, `ConfidenceEncoder.swift` | 원본은 PNG 를 한 줄로 쓰다가 밀리면 프레임을 버려 60장 설정에 여유가 없었음. 깊이 값 · 신뢰도 그림을 프레임에서 바로 복사해 두고 PNG 쓰기만 여러 줄에서 함(영상 · 자세는 순서대로 한 줄 그대로). 밀린 PNG 가 12장을 넘으면 그 프레임을 통째로 버려 깊이 수 = 자세 수를 지킴. **파일 이름 · 형식은 원본과 같음**(256×192, 깊이 16비트 mm, 신뢰도 8비트 0 · 1 · 2) |
| 진단 기록 | `Scan2Sim.swift` 의 `Scan2SimLog` | 촬영 화면의 세션 상태 · 1초마다 화면 밝기 · 빠르기를 앱의 `Library/Caches/scan2sim_log.txt` 에 적음 |
| 프로젝트 설정 | `StrayScanner.xcodeproj`, `Pods/`, `Podfile` | 앱 이름 `scan2sim`, 최소 iOS 15.0(Xcode 27 이 그 아래를 받지 않음), 번들 ID 변경, 같은 망의 http 서버 허용 |
| 앱 아이콘 | `Assets.xcassets/AppIcon.appiconset/`, `images/scan2sim-icon.svg` | 원본 Stray 로고 대신 scan2sim 아이콘(블록으로 쌓이는 방 — 스캔한 공간이 3D 지도로 조립됨). 원본 그림은 `images/scan2sim-icon.svg`, 18개 크기 PNG 는 이 그림을 1024 px 로 그린 뒤 줄여 만듦(불투명, 파일 이름 · `Contents.json` 그대로). 원본 저장소는 Git LFS 로 두는데, 여기는 LFS 없이 실제 PNG 를 넣음. `images/stray-logo.png` 는 원본 그대로 |

### 덜 찍힌 곳 표시의 기준

서버 엔진이 실제로 쓰는 조건에 맞췄습니다(`Scan2SimCoverage.swift` 위쪽의 상수).

- 녹화 중에 본 것만 셉니다. 녹화 시작 뒤 1초와 초속 1.5 m 를 넘는 동안은 세지 않습니다(엔진이 버리는 프레임).
- 깊이 신뢰도가 가장 높고 3.5 m 안인 화소만 셉니다.
- 같은 자리(10 cm 칸)를 서로 다른 프레임에서 3번 봐야 "찍힘"입니다.

알아 둘 한계:

- 처음에는 라이다 메시 중 안 찍힌 면만 파랗게 그렸는데, 메시가 3~4 m 안에서만 생겨 먼 곳이 "표시 안 됨"으로 보이고 바닥은 0.5초 만에 지워져 파란 것을 볼 틈이 없었습니다. 그래서 12.05 에 "전체를 덮고 찍힌 곳만 걷어 내기"로 뒤집었습니다. 이제 메시가 없는 먼 곳 · 못 읽은 곳도 파랗게 남습니다.
- 먼 곳은 3.5 m 안으로 가서 비춰야 걷힙니다(라이다와 서버 엔진의 거리 한계).
- 파란 곳을 지우려고 되돌아가면 긴 복도에서는 자세가 틀어집니다(`docs/capture_guide.md` 의 "복도는 한 방향으로만"). 방 단위 촬영에 씁니다.
- 유리 · 거울은 끝까지 파랗게 남을 수 있습니다. 걷히는 모양은 거친 메시를 따라가 가장자리가 뭉툭합니다.

### 녹화 중 밝기 · 색 고정 (미확인)

- 녹화를 누르는 순간 노출과 화이트밸런스를 지금 값으로 잠급니다. 미리보기 동안은 자동이라 비추는 곳에 맞게 잡혀 있고, 처음 1초는 서버 엔진이 버립니다.
- 끝내거나 촬영 화면을 떠나면 자동으로 되돌립니다. 실패하거나 지원하지 않는 기기에서는 기록만 남기고 녹화는 그대로 됩니다.
- 고정하면 밝은 곳에서 어두운 곳으로 갈 때 영상이 어두워지고, 어두운 곳에서는 위치 추적이 나빠질 수 있습니다(화면 밝기 25 아래 안내도 더 자주 뜰 수 있음). 위치 추적이 나빠지면 설정에서 끕니다.
- **이 코드는 Windows 에서 작성해 빌드도 실기기 시험도 안 했습니다.** 확인할 것: 밝은 곳 → 어두운 곳으로 걸어도 `rgb.mp4` 의 밝기가 프레임 사이에 안 흔들리는지, 녹화 후 미리보기가 다시 자동으로 돌아오는지, 위치 추적이 유지되는지, `Library/Caches/scan2sim_log.txt` 에 "밝기 · 색 고정" 줄이 남는지.

## 빌드 · 설치

무료 Apple ID(Personal Team)로 됩니다. Xcode 27.2 · macOS 27.2.1 에서 확인했습니다.

1. Xcode 에서 `StrayScanner.xcworkspace` 를 엽니다(`.xcodeproj` 가 아님).
2. `StrayScanner` 타깃 → Signing & Capabilities 에서 **Team** 을 본인 것으로, **Bundle Identifier** 를 겹치지 않는 값으로 바꿉니다. 저장소에는 Team 을 비워 두었습니다.
3. 폰을 케이블로 연결하고("이 컴퓨터를 신뢰" · 개발자 모드) 실행합니다.
4. 처음 실행 전에 폰의 설정 → 일반 → VPN 및 기기 관리에서 개발자를 신뢰합니다.

- **라이다 기기에는 Release 구성으로 설치합니다**(Xcode: Product → Scheme → Edit Scheme → Run → Build Configuration = Release, 명령줄: `xcodebuild … -configuration Release`). 디버그 구성은 깊이 PNG 저장이 느려 프레임을 2~3장에 한 장만 저장합니다 — 17 Pro Max 실측 초당 24~27장(디버그) → 59.5장(Release).
- Metal Toolchain 이 없다는 오류가 나오면 `xcodebuild -downloadComponent MetalToolchain` 으로 받습니다.
- 무료 서명은 **7일 뒤 만료**됩니다. 만료되면 다시 설치해야 하고, 폰에 저장된 촬영본은 남습니다.
- **Xcode Device Hub 의 화면 공유를 켜 둔 동안에는 폰 카메라가 검게 나옵니다**(기본 카메라 앱도 같음). 촬영할 때는 화면 공유를 끕니다.

## 쓰는 법

1. 촬영 목록 오른쪽 위의 서버 아이콘 → 서버 주소 · 접속 코드 → "연결 확인".
2. "Record new session" 으로 촬영합니다. 찍는 요령은 `../docs/capture_guide.md` 입니다.
3. 촬영본 → "올리기" → "서버로 올리기". 올리는 동안 앱을 화면에 띄워 둡니다(뒤로 가면 전송이 멈춤).
4. 끝나면 그 작업의 화면이 열립니다. 나중에는 "앞서 올린 작업" 에서 다시 엽니다.

다른 기기에서 찍은 촬영 폴더는 Finder(폰 → 파일 → scan2sim) 나 `xcrun devicectl device copy to --domain-type appDataContainer` 로 앱의 문서 폴더에 넣고 앱을 다시 열면 목록에 나옵니다(devicectl 쪽만 확인함).

원본의 "Share"(zip 으로 내보내기)도 그대로 있습니다.

## 확인한 것과 못 한 것 (12.05)

| 항목 | 상태 |
|---|---|
| 서명 · 설치 · 실행 | iPhone 13(iOS 27.0.1)에서 확인 |
| 깊이 없는 촬영 | iPhone 13 에서 확인 — 영상 1920×1440 · 60 fps, 위치 추적 정상, 프레임 누락 거의 없음 |
| 올리기 → 맵 생성 → 앱 안 3D 결과 | iPhone 13 에서 확인(12.04) — 라이다 기기로 찍은 촬영본(384 MB · 118초)을 앱에 넣어 올림 |
| 내려받기 → 공유 창 | iPhone 13 에서 확인(12.04) |
| 촬영 폴더 가져오기 · 올리기 전 검사 | iPhone 13 에서 확인(12.04) — 깊이 없는 촬영본은 "깊이 파일이 없음" 오류와 "그래도 올리기"가 나옴 |
| 앱 안 웹 화면 · 앞서 올린 작업 다시 열기 | iPhone 13 에서 확인 |
| 속도 경고 | iPhone 13 에서 확인 — 천천히 걸으면 안 뜨고 빠르게 걸으면 뜸 |
| 녹화 중 안내(1초 가만히 · 걸은 거리) | iPhone 13 에서 확인(12.05) |
| 되돌아옴 경고 · 가려짐 안내 | iPhone 13 에서 확인(12.05) — 처음에는 안 떠서 기준을 고친 뒤 뜸. 17 Pro Max 녹화에서도 되돌아옴이 잡힘 |
| 이 앱으로 깊이 있는 촬영 | iPhone 17 Pro Max 에서 확인(12.05) — 깊이 · 신뢰도 장수 = 자세 줄 수(46.7초 2784장, 초당 59.5장, Release 구성) |
| 이 앱의 깊이 촬영본 → 맵 생성 | iPhone 17 Pro Max 에서 확인(12.05) — 찍은 것을 앱에서 올려 서버가 맵을 만들고 결과가 열림 |
| 덜 찍힌 곳 표시 | iPhone 17 Pro Max 에서 확인(12.05) — 화면 전체가 파랗고 찍힌 곳이 걷힘, 바닥도 메시로 잡혀 약 85%가 걷힘(바닥 면 8.6만 중 파란 면 1.3만). 흰 메시 선도 화면에서 확인. 저장 프레임(Release): 저장을 여러 줄로 나눈 뒤 표시를 켠 2분 녹화(30 m)가 초당 60.0장 · 빠진 장 0(7328장). 그 전에는 같은 조건에서 평균 52장 · 끝 45장. 이 녹화로 서버 맵 생성까지 확인(복원 정확도 중앙 1.37 cm). **켠 촬영과 끈 촬영의 결과 품질 비교는 미확인** |

## 알아 둘 것

- 접속 코드는 앱 설정 저장소에 평문으로 둡니다(키체인 아님).
- 서버 쪽 계약은 `../docs/CONTRACT.md` 와 `../web/server.py` 를 따릅니다. 업로드 경로나 접속 코드 방식이 바뀌면 `Scan2Sim.swift` 도 고쳐야 합니다.
- 이 폴더는 `../tests/run.sh` 와 무관합니다(파이썬 시험이 읽지 않음).
