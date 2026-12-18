# 개발 도구: 스킬 · MCP 정리 (Windows ↔ Mac 공유용)

> 이 프로젝트는 Windows PC(문서·설계), **우분투 PC(주력 실행)**, MacBook M1 Pro(개발·선택적 AI 서버)에서 Claude Code 세션을 돌린다.
> 이 문서는 **어떤 스킬·MCP가 필요한지**, 그리고 **무엇이 폴더를 따라 공유되고 무엇은 기기마다 따로 설정해야 하는지** 정리한다.

---

## 0. 무엇이 어떻게 공유되나

| 종류 | 위치 | 맥에 자동으로 따라가나? |
|---|---|---|
| 프로젝트 지침 | `CLAUDE.md` | ✅ 저장소를 clone하면 따라감 |
| 설계·도구 문서 | `docs/` | ✅ |
| **프로젝트 MCP 설정** | `.mcp.json` | ✅ (처음 열 때 사용 승인 1회 필요) |
| 프로젝트 스킬 | `.claude/skills/` | ✅ |
| 사용자 스킬 | `~/.claude/skills/` (기기별) | ❌ 기기마다 따로 |
| 사용자 MCP 설정 | `~/.claude.json` (기기별) | ❌ 기기마다 따로 |
| Claude 자동 메모리 | `~/.claude/projects/...` (기기별) | ❌ → 그래서 중요한 결정은 `CLAUDE.md`·`docs/`에 적는다 |
| claude.ai 계정 커넥터 (Notion, Slack, Exa, Claude Docs 등) | 계정 | ✅ 같은 계정으로 로그인하면 사용 가능 |
| Anthropic 기본 스킬 (docx, pdf, xlsx, deep-research 등) | 계정/앱 | ✅ |

**원칙:** 두 기기에서 똑같이 쓰고 싶은 건 전부 **프로젝트 폴더 안**에 둔다.

### 장비 간 공유 방법
- **GitHub 공개 저장소 [taisooqq/sero](https://github.com/taisooqq/sero)** 로 공유한다. 각 장비에서 `git clone` 후 `git pull`로 맞춘다.
- 공개 저장소이므로 **API 키·토큰 등 비밀값은 `.env`에만** 넣는다 (`.gitignore`로 제외됨).
- 줄바꿈은 `.gitattributes`로 LF 통일 (Windows ↔ Linux/Mac 오가도 변경 없음).

---

## 1. MCP (Model Context Protocol 서버)

MCP = Claude가 외부 도구·데이터에 접근하게 해 주는 플러그인 서버.

### 1-1. 프로젝트 공유 MCP — `.mcp.json`에 등록됨
모든 항목이 Windows·Ubuntu·Mac 공통으로 동작하도록 OS 전용 경로 없이 작성했다.

| 이름 | 방식 | 이 프로젝트에서 쓰는 곳 | 준비물 |
|---|---|---|---|
| **context7** | 원격 HTTP | ROS 2, MoveIt 2, Gazebo, OR-Tools, Ultralytics(YOLO), PaddleOCR, MLX, pgvector 등 **최신 라이브러리 문서·예제 조회**. 버전이 자주 바뀌는 로봇/AI 라이브러리라 필수 | 처음에 `/mcp`에서 OAuth 로그인 |
| **huggingface** | 원격 HTTP | **모델 탐색**: Qwen 최신 버전, GGUF(우분투 PC용)·MLX(맥용) 변환본 유무, 라이선스, 데이터셋 검색 | 선택: HF 로그인 시 한도 증가 |
| **sequential-thinking** | 로컬 (uvx) | 적재 알고리즘·아키텍처 같은 복잡한 설계를 단계별로 정리 | `uv` 설치 |
| **memory** | 로컬 (uvx) | 세션 간 기억 저장·검색 | `uv` 설치. ⚠ 저장소가 **기기별 로컬**이라 Windows와 Mac의 기억은 서로 공유되지 않음 → 중요한 건 docs에 기록 |

> 사용자 설정(`~/.claude.json`)에 같은 이름의 서버가 이미 있으면 겹칠 수 있다. 문제가 생기면 한쪽만 남긴다.

### 1-2. 계정 커넥터 — 별도 설정 없이 사용 (claude.ai 계정)
| 이름 | 쓰는 곳 |
|---|---|
| **Exa** | 웹 검색·논문/블로그 조사 (3D bin packing 논문, 택배 적재 사례, 로봇 그리퍼 등) |
| **Notion** | 회의록·의사결정 기록을 노션에 남기고 싶을 때 |
| **Claude Docs** | 공유용 문서(보고서, 기획서) 작성 |

### 1-3. 구현 단계에서 추가 검토 (지금은 미등록)
| 후보 | 언제 | 용도 |
|---|---|---|
| **PostgreSQL MCP** | DB 붙일 때 (P2~) | 적재 계획·박스 데이터를 Claude가 직접 조회해서 디버깅 |
| **Neo4j MCP** | Neo4j 도입 시 | 주소 계층 그래프 조회 (Neo4j 공식 MCP 존재) |
| **ROS 2 MCP** (예: rosbridge 기반 `ros-mcp-server`) | ROS 2 연결 후 (P4) | Claude가 토픽 확인·명령 발행. ⚠ 로봇을 직접 움직일 수 있으므로 **시뮬레이션에서만** 사용 |
| **GitHub MCP** 또는 `gh` CLI | Git 저장소 만든 뒤 | 이슈·PR 관리 |
| Playwright 등 브라우저 MCP | 대시보드 만들 때 (P3) | 웹 대시보드 화면 테스트 |

---

## 2. 스킬 (Skills)

스킬 = 특정 작업에 대한 절차·규칙 묶음. Claude가 상황에 맞으면 자동으로 불러와 따른다.

### 2-1. 기본 제공 스킬 중 이 프로젝트에서 쓸 것 (설치 불필요)
| 스킬 | 쓰는 곳 |
|---|---|
| `deep-research` | 시뮬레이터·모델·적재 알고리즘 비교 조사 보고서 |
| `dataviz` | 적재율, 박스 수별 계산 시간 같은 실험 결과 차트, 대시보드 |
| `xlsx` | 합성 테스트 데이터(주소·박스 목록) 엑셀로 주고받을 때 |
| `run` | 시뮬레이션·앱 실행해서 결과 확인 |
| `code-review`, `simplify` | 구현 후 코드 점검 |
| `init` | 코드가 생긴 뒤 `CLAUDE.md` 보강 |

### 2-2. 기존 사용자 스킬 (Windows에만 있음, 공유 안 함)
| 스킬 | 판단 |
|---|---|
| `opencv-python` | OpenCV 실습용 예제 규칙 → 이 프로젝트와 목적이 달라 공유하지 않음 |
| `python-debug` | Windows Anaconda 경로가 들어 있음 → 맥에서 그대로 쓰면 안 됨 |
| `prefer-mcp` | MCP 우선 사용 규칙 → 같은 내용을 `CLAUDE.md`의 "작업 방식"에 반영함 |

### 2-3. 구현 단계에서 만들 프로젝트 스킬 (`.claude/skills/`에 추가 예정)
반복되는 작업이 생기면 스킬로 만든다. 지금은 계획만 적어 둔다.

| 스킬 (예정) | 내용 | 만드는 시점 |
|---|---|---|
| `sero-env` | 우분투 PC 환경 세팅·점검 (NVIDIA 드라이버·CUDA 버전, ROS 2, Gazebo, Docker DB, 모델 다운로드) | 환경 설치할 때 |
| `sero-plan-check` | 적재 계획 검증 절차: LIFO 위반, 겹침, 받침 면적, 무게 순서, 무게중심, 문 접근성, 하중 초과 체크 | P0 |
| `sero-dataset` | 합성 주소·박스 생성 규칙 (한국 주소 형식, 박스 크기 분포) | P0 |
| `sero-sim` | Gazebo 월드 실행·카메라 이미지 저장·떨림 기준 테스트·적재 결과 확인 | P1 |
| `sero-ros2` | colcon 빌드, launch 실행, 토픽·TF 점검, MoveIt 2 계획 확인 | P1 |
| `sero-models` | Ollama/llama.cpp(우분투)·MLX(맥)로 모델 띄우기, 서버 주소 전환, 그래픽 메모리 확인, 벤치마크 | P2 |

---

## 3. 장비별 처음 세팅 체크리스트

### 공통 (Claude 세션을 돌리는 모든 장비)
1. Claude Code(데스크톱 앱 또는 CLI) 설치 → **같은 claude.ai 계정**으로 로그인
2. 저장소 가져오기
   ```bash
   git clone https://github.com/taisooqq/sero.git
   ```
3. `uv` 설치 (sequential-thinking, memory MCP 실행용)
4. 프로젝트 폴더에서 Claude Code 실행 → `.mcp.json` 서버 사용 **승인**
5. `/mcp` 에서 **context7** (필요하면 huggingface) 로그인

### 우분투 PC (주력, P1 전까지)
1. **Ubuntu 24.04 듀얼부팅** 설치 (기존 Windows 유지)
2. NVIDIA 드라이버 설치 → `nvidia-smi`로 GTX 1060 인식 확인
3. `uv` 설치
   ```bash
   curl -LsSf https://astral.sh/uv/install.sh | sh
   ```
4. 구현 단계에서 추가: ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic(`ros-jazzy-ros-gz`), Docker(PostgreSQL/pgvector), Ollama
5. ⚠ GTX 1060(Pascal)은 최신 CUDA/PyTorch 지원이 빠지는 추세 → PyTorch·CUDA 버전은 설치 시 호환 확인

### 맥북 M1 Pro (선택)
1. macOS 그대로 사용 (**듀얼부팅 안 함**)
2. `uv` 설치
   ```bash
   brew install uv
   ```
3. 필요해지면: MLX(`mlx-vlm`)로 VLM 서버, UTM/Docker로 Ubuntu ARM64 (ROS 2 노드 테스트용)

---

## 4. 용어 정리

| 용어 | 뜻 |
|---|---|
| MCP | Claude가 외부 도구·데이터를 쓰게 해 주는 서버 규격 |
| 스킬 | 특정 작업 절차를 담은 문서 묶음, Claude가 상황에 맞게 자동 사용 |
| `.mcp.json` | 프로젝트에 같이 저장되는 MCP 설정 파일 |
| `CLAUDE.md` | 세션이 시작될 때 Claude가 먼저 읽는 프로젝트 지침 |
| uv / uvx | 파이썬 패키지 관리자 / 파이썬 도구를 설치 없이 바로 실행하는 명령 |
| 듀얼부팅 | 한 컴퓨터에 OS 두 개를 설치하고 부팅할 때 고르는 방식 |
| Gazebo | ROS 생태계의 공식 로봇 시뮬레이터 |
| MoveIt 2 | ROS 2용 로봇팔 동작 계획 프레임워크 |
| MLX | 애플 실리콘용 머신러닝 프레임워크 (맥에서 LLM/VLM 실행) |
| GGUF / Ollama | 로컬 LLM용 압축 모델 형식 / 그 모델을 쉽게 띄우는 도구 (우분투 PC용) |
| 벡터 DB | 의미가 비슷한 데이터를 찾는 검색용 DB (RAG) |
| 그래프 DB (Neo4j) | 데이터 사이의 관계를 저장·탐색하는 DB |
