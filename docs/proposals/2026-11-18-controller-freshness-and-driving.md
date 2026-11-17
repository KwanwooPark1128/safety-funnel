# 제어 주기와 실제 주행을 구분한 검토안

Problem: 개인 CARLA/Autoware 연결에서 20 ms 요청에 설치된 controller의
30 ms 기본 주기가 맞지 않아 archived D 요청에 stale 응답이 반복됐습니다.
개인 수정은 `src/bridge/docker_ros.py::DockerRosController.connect`,
`tools/bridge_ros_server.py::RosSession`, `tools/bridge_integration_run.py`에 있습니다.
팀 핵심 코드로 자동 이식하지 않고 읽기 전용 감사 도구만 추가합니다.

Proposal: 팀이 제어 연결을 채택할 때 simulation step과 controller 주기를
명시적으로 묶고 실행 중 ROS parameter receipt로 확인해 주세요.
개인 수정은 요청값 검증, `ctrl_period` 전달, 실행 노드 관측값 확인을 포함합니다.
freshness 허용 기준을 완화하지 않았습니다.

Values: 새 실험 상수를 도입하지 않습니다. 0.02 s는 기존 simulation step,
0.03 s는 당시 설치된 controller 기본값입니다. 개인 수정 source는
[`d39b0e7`](https://github.com/GORANRI/safety-funnel-lab/commit/d39b0e71dd1116d23dab43cfe1cc7b508a1d271a)입니다.

## 확인한 결과와 해석

| 확인 범위 | 관측 | 의미와 한계 |
|---|---|---|
| 동일 archived D 요청 171개, 실제 설치 ROS controller | 기본 설정 accepted 114 / rejected 57, 0.02 s 설정 accepted 171 / rejected 0 | 이 요청열의 stale 문제 해소. CARLA 주행 결과가 아님 |
| 이후 실제 CARLA C·D 각 1회, 수정 source 동일 | 각 ROS fresh 340/340, fallback 68/68, 6.8 s에 `off_road`, valid_merge=false | 이번 pair는 freshness 중단 없이 진행했지만 두 arm 모두 합류 실패 |

두 실제 주행은 recorded actor 초기 상태와 Prius geometry가 일치했습니다.
다만 legacy 초기화의 요청 속도와 실제 속도 차이 및 약 -29.37 m/s² 초기
가속도 과도상태가 남았습니다. 나머지 동역학 가정과 C/D 마진의 CARLA coverage도
미검증입니다. planner emergency 표시는 실제 emergency braking과 다릅니다.
이 두 장면으로 순위, 성공률 또는 안전성을 주장할 수 없습니다.

## How to check

팀 도구는 planner import, ROS 실행, threshold 변경 없이 archived reply JSONL만
읽습니다. 누락된 freshness, 중복 frame, request/reply frame 불일치, 모순된
accepted 상태는 오류로 종료하고 실패 응답도 분모에 보존합니다.

```bash
python tools/controller_freshness_summary.py /path/to/REPLIES.jsonl
make test VENV=/home/brl1/Downloads/sonseongmin/01_working/envs/safety-funnel
```

팀 main `50e47b81c6e2b72daf963b0d11461049c83f223c` + 새 도구에서
`235 passed`를 확인했습니다. 최초 다른 기존 환경은 pytest 누락으로 실패했고
이미 pytest가 있는 프로젝트 환경으로 위 명령을 실행했습니다.
새 테스트는 synthetic reply fixtures이며 실제 주행 성능 시험이 아닙니다.

원본은 Ubuntu `02_results/sf_cpu_followup_20261117/`에 보존합니다.
재집계 입력은 `D_EXACT_WIRE_ROS_REPLAY_20261117_01/REPLIES.jsonl` 및
`D_EXACT_WIRE_ROS_REPLAY_20261117_PERIOD02/REPLIES.jsonl`입니다.
SHA-256은 각각 `6bd2bc3d9aea7f33a1177b57868abaf371f48df08df527e744de3b0194808123`,
`d2dd11c8f62071b662c40f00e24c98ddd2d3ba19a5eb2a2c452ca17b809a9b92`입니다.
실제 주행은 `DD01_CD_PERIOD02_OVERNIGHT_20261117_01/episodes/`의
`slot_01_C_dd01_dev_closing_rear_v1`과 `slot_02_D_dd01_dev_closing_rear_v1`입니다.
전체 source/요약/개별 RESULT 해시는
[개인 publication branch](https://github.com/GORANRI/safety-funnel-lab/tree/codex/overnight-research-publication-20261118)
`docs/research/evidence/OVERNIGHT_CONTROLLER_AND_DRIVING_20261118.json`에 있습니다.
raw trace, 영상, exiD 데이터는 이 PR에 넣지 않습니다.

Risks: 주기 변경은 제어 출력도 바꿀 수 있으므로 단순 통신 성능 개선으로
주행 안정성을 추정하면 안 됩니다. S1–S8 기준은 유지하며, 초기 과도상태와
fallback 원인을 먼저 분리한 뒤 동일 조건의 별도 bounded 주행으로 확인해야 합니다.
팀 핵심 코드와 평가 기준의 채택 판단은 owner review에 남깁니다.
