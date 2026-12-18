# sero — 물류센터 트럭 적재 로봇 (Vertical AI + Robotics)

택배 박스를 **배송 주소(배송 순서)에 따라 1톤 탑차의 적재 순서·적재 위치를 정하고 로봇이 적재**하는 시스템.
Vision AI + VLM + LLM + 최적화 솔버 + ROS 2 + 시뮬레이션.

## 현재 단계 (2026-12-18)
- **구상·틀 잡기 단계.** 코드·환경 설치는 사용자가 요청할 때만 진행한다.
- 설계 문서: [docs/architecture.md](docs/architecture.md)
- 필요한 스킬·MCP와 설치법: [docs/tooling.md](docs/tooling.md)

## 실행 환경
| 용도 | 기기 | 비고 |
|---|---|---|
| **실제 구동** | MacBook M1 Pro (macOS, ARM64) | NVIDIA 없음 → Isaac Sim 불가 |
| 구상·문서 편집 | Windows 11 PC | Intel 내장 그래픽만 있음, WSL2 Ubuntu 24.04 있음 |

- 모든 코드·스크립트는 **맥(ARM64)에서 돌아가는 것이 기준**이다. Windows 전용 경로·명령(`C:\...`, `.exe`, PowerShell 전용 문법)을 코드나 설정에 넣지 않는다.
- 경로는 상대경로, 실행은 `python -m ...` / `uv run ...` 형태로 OS에 독립적으로 쓴다.

## 확정된 결정
- **트럭**: 1톤 탑차, **뒷문 + 옆문** 모델 한 종류로 시작. 단, 트럭 규격은 코드에 박지 말고 `TruckSpec` 데이터로 받는다 (나중에 차종 확장).
- **카메라 2대**: 전체 조망 고정 카메라 + 로봇 손목 카메라.
- **시뮬레이터**: MuJoCo (맥 네이티브). ROS 2는 RoboStack(conda)으로 연결.
- **LLM/VLM**: 맥 로컬 실행 (MLX 또는 Ollama), Qwen 계열 우선.
- **DB**: PostgreSQL + pgvector로 시작, Neo4j(그래프)는 필요해지면 추가.

## 설계 원칙
1. **LLM은 계산하지 않는다.** 적재 위치·경로는 결정론적 솔버가 계산하고, LLM은 도구 호출로 오케스트레이션·예외 처리·설명만 한다.
2. **VLM은 이벤트 때만 호출한다** (박스 집을 때, 적재 완료 검증 때). 매 프레임 처리는 경량 검출 모델(YOLO 등)이 담당.
3. **바코드 → DB 조회가 기본**, VLM은 송장 손상·손글씨·취급표시 같은 예외용.
4. `core/`의 데이터 모델(Parcel, TruckSpec, LoadPlan)을 먼저 고정하고, 나머지 모듈은 이것만 공유한다.

## 작업 방식
- 라이브러리 API(MuJoCo, ROS 2, OR-Tools, MLX 등)가 최신인지 불확실하면 **context7 MCP**로 확인한다.
- 모델 선택(Qwen 버전, MLX 변환본 유무)은 **Hugging Face MCP**로 확인한다.
- 설명·문서는 한국어로 쓴다.
