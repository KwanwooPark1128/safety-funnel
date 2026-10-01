# A/B/C/D 비교 완료 보고 — 2026-10-01

추가 주행 없이 저장된 결과만 집계했다. 분석 exit code0. 같은12개 design seed × reactive/non_reactive ×4모델, 총96건이며 누락·중복이 없다. B는250design seed의 사전 규칙으로 선택한0.5m 잠정값, C는C2, D는D2 및 원래 frozen bicycle NLP이다.

| 교통 모드 | 모델 | 합류 /12 | 교통 emergency | 계획 emergency | 실패40초 처리 평균시간(s) |
|---|---|---:|---:|---:|---:|
| reactive | A | 10 | 1 | 1 | 14.983 |
| reactive | B | 11 | 1 | 0 | 13.708 |
| reactive | C | 10 | 0 | 2 | 16.563 |
| reactive | D | 9 | 3 | 0 | 17.423 |
| non_reactive | A | 10 | 1 | 1 | 14.975 |
| non_reactive | B | 11 | 1 | 0 | 13.700 |
| non_reactive | C | 10 | 0 | 2 | 16.552 |
| non_reactive | D | 9 | 3 | 0 | 17.403 |

시간은 모의 주행의 완료시간이다. 실패는40초로 처리했으며 CPU 계산시간이 아니다. 성공한 사례만 골라 평균내는 편향을 피하기 위한 사전 효용 지표다. 96건 전체80합류·16emergency, 관측 ego/주변차 접촉0·void0. 중단을 안전 정지 성공으로 해석하지 않는다.

## 짝지은 성공/실패 분석

각 동일seed에서 두 모델의 합류 여부를 비교한다. 두 모드에서 아래 숫자는 같다.

| 비교 | 뒤 모델만 성공 | 앞 모델만 성공 | 동률 | 뒤−앞 합류율 차이 | 기술적95% seed bootstrap 구간 | exact McNemar p / Holm p |
|---|---:|---:|---:|---:|---|---|
| A–B | 1 | 0 | 11 | 8.33%p | [0.00, 25.00]%p | 1.0 / 1.0 |
| B–C | 0 | 1 | 11 | -8.33%p | [-25.00, 0.00]%p | 1.0 / 1.0 |
| C–D | 1 | 2 | 9 | -8.33%p | [-33.33, 16.67]%p | 1.0 / 1.0 |

6개 사전 비교(3pair×2mode)에 Holm 보정을 적용했다. 모든p=1.0이며 차이를 검출하지 못했다. 이는 모델들이 같거나 동등하다는 증명이 아니다. 12개는 이전에 노출된 design 장면이고 B 선정에 포함된 seed라 최종 독립 평가도 아니다. bootstrap은 기술적 요약이며 선택 편향을 해결하지 않는다. 두 모드를 합쳐24독립장면으로 세지 않는다.

## 어느 장면에서 달랐나

- seed17: D만 합류; A/B는traffic emergency, C는planning emergency.
- seed82·174: A/B/C합류, Dtraffic emergency.
- seed157: Aplanning emergency, B/C/D합류.
- seed245: A/B합류, Cplanning emergency, Dtraffic emergency.
- 나머지7개seed: 네 모델 모두 합류.

reactive/non_reactive의 성공·실패 패턴은 같은12개에서 동일했다. 평균 효용시간은 조금 다르지만, 이 기본 장면 집합에서 반응성이 합류 성공 여부를 개선했다고 입증할 수 없다. 별도의 controlled 양보 demo 결과와 섞지 않는다.

## 유효범위와 비교 계약

동일 초기 상태hash·40초 실험길이·zero latency상태·runtime version을 모든24개seed/mode묶음에서 재확인했다. 원래 명령과 frozen기본값은 noise none, route 제한없음, traffic carry비활성으로 일치한다. frozen source 사이 차이는 추종오차 telemetry, 비활성 route/carry 옵션, margin metadata, 미사용 profile 검사 등이며 차이 검토를 별도 파일에 남겼다. 원래 행에는 공통계약 객체가 없어 자동보고의 manual_provenance_review_required 표기를 유지한다. 제한된 수동 검토를 동일 바이너리 증명으로 승격하지 않는다.

D는 기록된 옛 source/hash와 checker에 대한 결과다. 분석 도구의 legacy hash literal과 실제 D hash가 다를 수 있으므로 legacy_checker_rows 숫자를 최종 checker 사용의 증거로 해석하지 않는다. 최신 hardened D의 전체 비교가 완료됐다고 쓰지 않는다.

C의feature-conditioned 여유폭과 D의global 여유폭, 목적함수·도로 경계 검사·jerk 표현 차이가 있다. 따라서 C–D차이를 상태 수나 모델정밀도 하나의 인과효과로 분리할 수 없다. 전체 실제운동 제약 통과·RSS·사고책임·실시간성은 이번 집계로 검증되지 않는다.

B0.5m 전체250장면에는 seed195 도로 이탈1건이 있으나 이번12seed에는 포함되지 않는다. 비교표에서0건이라고 전체B에도 도로이탈이 없었다고 주장하지 않는다. B는 안전최적값이 아닌 기존선정규칙의잠정결과다.

## 이번에 완료한 것과 남은 연구 판단

완료: B사전선정 결과를 반영한96건 comparison, A–B/B–C/C–D paired분석, 실패 포함 집계, 조건·source 검토. 추가배치·코드수정·전체테스트 재실행 없음.

현재 주어진 장면에서는 B가 합류 건수상 가장 많지만, 통계적으로 우월하다고 결론낼 근거는 부족하다. C가 D와 동등하게 안전하면서 더 빠르다는 원래 연구가설도 아직 입증되지 않았다. 다음 연구의 우선조건은 noisy초기관측/실제지연에 대한 margin검증과 단독계산시간 측정이다. finalholdout1000..1299는 실행하지 않았다.

산출물: stage7-ABCD-comparison-complete-20261001.json, stage7-ABCD-provenance-review-20261001.json, stage7-ABCD-source-provenance-diff-20261001.txt. 원시 입력은 각source_files의SHA256로 추적할 수 있다.
