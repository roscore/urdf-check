# urdf-check · URDF 점검기

![urdf-check: 샘플 로봇 점검 화면 / sample robot check](docs/screenshot.png)

▶ 바로 써 보기 / Try it now: 저장소 About 링크 / see the repo About link

로봇 설명 파일(URDF, MJCF 일부)을 끌어다 놓으면 3D로 보여 주고, 규칙 기반으로 **정상 / 주의 / 문제**를 판정하는 브라우저 도구예요. 항목마다 이유 하나와 고치는 법 하나를 보여 주고, 문제가 있는 링크는 장면에서 빨강(문제)·주황(주의)으로 빛나요.

- 모든 처리는 브라우저 안(Rust → WebAssembly)에서 해요. **파일은 기기 밖으로 나가지 않아요.** 네트워크 요청, 분석 도구, 외부 글꼴이 없어요.
- **정직한 범위:** 이 도구는 문서화된 임계값을 쓰는 규칙 기반 점검 도우미예요. 물리 엔진 검증기가 아니고, 대상 시뮬레이터(Gazebo, MuJoCo, Isaac 등)에서 모델을 직접 불러 보는 일을 대신하지 않아요.

## 사용법 (3단계)
1. 페이지를 열면 문제 4개를 심어 둔 샘플 로봇이 먼저 떠요. **불러오기** 탭에서 파일을 놓거나, 고르거나, 내용을 붙여넣으세요.
2. 위쪽 판정 칩(전부 정상 / 주의 필요 / 문제 있음)과 **점검** 탭의 항목을 보세요. 항목을 누르면 해당 링크로 카메라가 이동해요.
3. **관절** 탭에서 슬라이더나 "랜덤 포즈"로 자세를 바꿔 충돌 형상 겹침을 다시 확인하고, CSV 또는 "보고서 복사"로 결과를 가져가세요.

3D 보기: 끌기 = 회전, 오른쪽 끌기/Shift+끌기/두 손가락 = 이동, 휠/핀치 = 확대, 더블클릭 = 처음 시점. 레이어: 외형, 충돌(반투명), 좌표계, 관절축, 관성 상자, 무게중심, 문제만 보기. WebGL2가 없으면 위에서 본 2D 보기로 바뀌고 점검은 그대로 돼요.

## 지원하는 태그
- **URDF:** `robot`, `link` (`inertial` origin/mass/inertia, `visual`/`collision` origin + box/cylinder/sphere/mesh, capsule), `joint` (revolute/continuous/prismatic/fixed/floating/planar, parent, child, origin xyz/rpy, axis, limit, mimic; dynamics는 읽고 넘어감), `material` (rgba, 이름 참조).
- **MJCF 일부:** `mujoco/worldbody/body` 트리, `pos`/`quat`/`euler` (`compiler angle` 존중, 기본값 degree), `joint` (hinge/slide/ball/free, axis, range, limited, pos), `freejoint`, `geom` (box/sphere/capsule/cylinder, size/fromto; ellipsoid는 상자로 근사, plane은 무시), `inertial` (mass, diaginertia/fullinertia). inertial이 없으면 geom에서 밀도 1000으로 추정해요.
- 메시 파일은 읽지 않아요(파일 접근 없음). 작은 반투명 대리 상자로 보여 주고 "메시 파일은 브라우저에서 읽지 않아요" 참고 항목을 붙여요. 메시는 충돌·관성 비교에서 빠져요.
- xacro(`xacro:` 태그 또는 `${`)는 "xacro를 먼저 전개하세요" 오류를 내요. XML 오류는 "12행 5열: 닫는 태그가 없어요 <link>"처럼 위치를 알려 줘요. 최대 약 5 MB.
- 알려진 한계: MJCF의 `default`/`childclass`, `include`, body 하나에 관절 여러 개(첫 관절만 사용), `eulerseq`는 지원하지 않아요.

## 점검 규칙과 임계값

| # | 규칙 | 판정 |
|---|---|---|
| 1 | 링크 없음 · 링크/관절 이름 중복 · 관절이 없는 링크를 가리킴 · 부모가 둘인 링크 · 관절 고리(루트에서 닿지 않는 링크) · 루트가 둘 이상(가장 큰 트리 밖의 루트 = 연결 안 됨) | 문제 |
| 2 | revolute/prismatic에 `<limit>` 없음(URDF) · lower ≥ upper · effort ≤ 0 또는 velocity ≤ 0(URDF) · 축 = 0 벡터 | 문제 |
| 2 | revolute 범위 upper − lower > 2π (continuous 권장) · ‖axis‖ ≠ 1 (abs(‖axis‖ − 1) > 1e-6, 자동 정규화) | 주의 |
| 3 | 질량 ≤ 0 · 관성 행렬 최소 고유값 λ₁ ≤ 0 (양의 정부호 아님) · 삼각부등식 λ₁ + λ₂ < λ₃ − 1e-9·tr(I) (주관성 모멘트 λ₁ ≤ λ₂ ≤ λ₃) | 문제 |
| 3 | 움직이는 링크의 질량 < 1e-4 kg · 움직이는 링크의 λ₁ < 1e-9 kg·m² · 움직이는 링크에 inertial 없음 | 주의 |
| 3 | 형상 타당성: 충돌(없으면 외형) 형상의 링크 좌표계 AABB 크기 s, 같은 질량의 꽉 찬 상자 tr(I_box) = m(s_x² + s_y² + s_z²)/6, 비율 r = tr(I)/tr(I_box)가 r > 10 또는 r < 0.1 | 주의 |
| 3 | 무게중심이 AABB 밖으로 나간 거리 벡터 길이 > 0.5 × AABB 대각선 | 주의 |
| 4 | 전체 질량 Σm < 0.1 kg 또는 > 500 kg. 질량 탭: 전체 질량, 링크별/하위 트리 질량 표, 전체 무게중심(3D에 공과 바닥 투영) | 주의 |
| 5 | 영점 자세(그리고 슬라이더 자세)에서 부모/자식이 아닌 링크 쌍의 충돌 형상이 겹침. 기본형 → 방향 상자(OBB), OBB–OBB는 15축 분리축 정리(SAT), 구–구/구–상자는 정확 계산, 1e-6 m 이하 접촉은 제외. 원기둥·캡슐은 OBB로 보수적으로 근사 · 움직이는 링크에 collision 없음 | 주의 |
| 6 | 관절 원점 거리 > 5 m · 모델 전체 경계 상자의 가장 긴 변 > 10 m (mm를 m로 쓴 의심) | 주의 |

"움직이는 링크" = 부모 관절이 fixed가 아닌 링크. 항목(링크/관절)의 판정은 그 항목 결과 중 가장 나쁜 것이고, 전체 판정은 가장 나쁜 결과 하나를 이유로 보여 줘요. 메시 안내는 "참고"이며 판정에 들어가지 않아요.

## 빌드
Rust stable, `wasm32-unknown-unknown` 타깃, Trunk 0.22가 필요해요.
```sh
cargo test
trunk build --release --offline   # dist/ 에 정적 파일 생성
bash tools/privacy_check.sh
```

구조: `crates/uc_core` (순수 로직: XML 파서, URDF/MJCF → 모델, 순기구학, 점검, 한국어/영어 문구, 샘플, OBB SAT; 호스트에서 테스트) · `crates/uc_web` (wasm-bindgen + web-sys, WebGL2 렌더러, UI). `index.html`의 CSP는 Trunk가 넣는 인라인 부트 스크립트를 sha256 해시로만 허용해요(`filehash = false`로 바이트가 고정). 부트 스크립트가 바뀌면 해시를 다시 계산하세요.

자동화 테스트용 훅: `window.__urdfcheck_probe(name)`이 `link:<이름>`, `view`, `finding0`, `joint:<이름>`의 화면 좌표(CSS 픽셀)를 JSON으로 돌려줘요.

## 라이선스
MIT — LICENSE 참고 (urdf-check contributors). 코드와 샘플 로봇은 모두 직접 만든 것이에요.

---

# urdf-check (English)

Drop a robot description (URDF or a basic MJCF) and see the robot in 3D with a rule-based verdict **OK / Warning / Problem** for the whole model and for every link and joint: one plain reason and one fix per finding, with offending links glowing red (problem) or amber (warning).

- Runs entirely in the browser (Rust → WebAssembly). **Your file never leaves the device.** No network requests, analytics or external fonts.
- **Honest scope:** a rule-based sanity checker with documented thresholds. It is not a physics-engine validator and does not replace loading the model in your target simulator (Gazebo, MuJoCo, Isaac, ...).

## How to use
1. The page opens with a sample robot that has four planted faults. In **Load**, drop, choose or paste your file.
2. Read the verdict chip in the top bar and the **Check** list; click a finding to fly to that link.
3. Pose the robot in **Joints** (sliders, "Random pose") to re-test collision overlap, then export the CSV or copy the text report.

Supported tags, rules and thresholds are the same as in the Korean section above: structure (duplicates, missing links, two parents, cycles, extra roots), joint limits (missing limit, lower ≥ upper, range > 2π, effort/velocity ≤ 0, zero or non-unit axis), inertia (mass ≤ 0, not positive definite, triangle inequality on principal moments with tolerance 1e-9·trace, tiny mass < 1e-4 kg, tiny inertia < 1e-9, missing inertial, plausibility ratio against a solid box filling the geometry outside 0.1–10×, COM outside the geometry box by more than half its diagonal), mass totals (< 0.1 kg or > 500 kg), collision overlap between non-adjacent links at the zero pose and the current pose (OBB SAT, exact sphere tests), missing collision geometry, and scale (joint offsets > 5 m, model > 10 m). Meshes are not read; they appear as small proxy boxes with an info note. Xacro must be expanded first.

Build: `cargo test`, `trunk build --release --offline`, `bash tools/privacy_check.sh`. License: MIT (urdf-check contributors).
