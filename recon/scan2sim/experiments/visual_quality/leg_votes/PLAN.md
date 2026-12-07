# 의자 다리를 사진으로 세우기 — 할 일 (설계: `DESIGN.md`)

실험 스크립트라 단위 시험 대신 단계마다 눈으로 확인할 산출물(그림 · 수)을 둔다. 코드는 `leg_votes/leg_votes.py` 하나, 단계는 함수로 나눔.
파이썬: `s2s_env`(3.11), `PYTHONUTF8=1`, `S2S_FRAME_SHIFT=-1`.

## 공통 조건
- 있던 메쉬는 지우지 않는다. 안 찍힌 다리를 지어내지 않는다. 엔진 · 서버 파일은 건드리지 않는다.
- 그림 · 메쉬 · 촬영본은 저장소에 넣지 않는다(출력은 작업 폴더). 커밋하면 바로 푸시(이 실험 폴더 한정).

## 놓치기 쉬운 것
1. 의자 둘이 붙어 있으면 좌석 덩어리가 하나로 잡힘 → 넓이 0.6 m² 넘으면 의자 아님으로 두지 말고 보고(`chairs.json` 에 표시).
2. 책상 밑에 반쯤 들어간 의자 → 책상 판이 사진을 가림. 가림 검사(LiDAR 깊이로 앞이 막힘)가 이걸 걸러야 함.
3. 크롬 다리의 밝은 비침 → '가는 것' 지도가 밝은 줄 · 어두운 줄 둘 다 잡아야 함.
4. 바닥 타일 줄눈(곧은 선) → 바닥 위 1 cm 아래 칸은 투표에서 뺌.
5. 사람 찍힌 프레임 → 그림에 쓰지 않음.

## 1. 의자 · 사진 고르기
- `find_chairs(V, F, keep, zf) -> list[dict(id, center, box_min, box_max, seat_area)]`
- `pick_frames(cam, chair, win_s=40) -> list[int]` (키프레임 번호, 방향 퍼짐 ≥ 30도, 6장 이상)
- 확인: `--dump` 의 `chairs.json` · 평면도 그림에 의자 번호 → 회의 의자 번호를 사진(키프레임 1728)과 맞춰 찾음.

## 2. '가는 것' 지도
- `thin_map(img, roi) -> float32[H, W] 0..1` (LSD 길이 ≥ 20 px + 밝은 · 어두운 줄 반응, 두께 3 ~ 30 px)
- 확인: 회의 의자의 사진 4장에 지도를 겹친 그림 — 다리가 밝고 바닥 줄눈은 약해야 함.

## 3. 투표 → 다리
- `vote(chair, frames, maps, depths) -> (grid, photo_score, seen, spread)`, `extract_legs(mask, chair, mesh) -> list[dict(poly, radius, color, views, score)]`
- 확인: 회의 의자 다리 수(사진: 4), 투표에 안 쓴 사진에서 재투영 일치율, 평면도에 다리 자리.

## 4. 메쉬 · 그림
- `extra_NNN.npz` + `result.json["leg_votes"]`, `vt_legs.py --no-wheels`
- 확인: `boards/cmp_ko.py` 실제 사진 | 전 | 후 (투표에 안 쓴 사진) → 사용자에게 보여 줌. **여기서 멈추고 판정 받음.**

## 5. 넓히기 (사용자 판정 뒤)
- 연구실 의자 전부 → 복도 · 강의실 엉뚱한 막대 0 → 기준 결과 다시 만들기 · HANDOVER 00절 갱신.
