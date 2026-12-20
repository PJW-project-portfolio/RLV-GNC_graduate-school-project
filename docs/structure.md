# Project 4 구현과 검증

과제 지시서 RSLV_GNC_Project4.pdf의 페이지를 기준으로 정리했다.

| 범위 | 구현 위치와 확인 방법 |
|---|---|
| 3~5쪽 착륙 연소, 제어기, 기준 궤적 | src/model.py의 simulate와 src/servo.py의 advance가 Team 3의 기체 특성과 짐벌 응답을 적용한다. src/guidance.py에서 변환한 Project 3 각도와 각속도를 고정형 PD와 LQR에 동일하게 전달한다. |
| 6쪽 세 실험 | CASES에서 정상 조건 대비 짐벌 한도와 관성비를 각각 독립적으로 변경한다. |
| 7~8쪽 지표 | Run.metrics에서 시간 적분 RMS, 최대 절대 오차, 최대 실제 입력, 포화 시간과 비율을 계산한다. |
| 8쪽 그림 1~5 | 기존 보고서의 그림 1은 reports/loop.tex의 제어 도식이다. src/paper.py가 생성하는 state와 nominal을 그림 2로 묶고 actuator, limited, uncertain을 그림 3~5에 배치한다. |
| 9~10쪽 기술 논의와 제출물 | reports/report.pdf와 TeX 원본, reports/metrics.csv, src 및 requirements.txt |
| 검증 | tests/test_model.py에서 기준 경계값, 입력 제한, 지표, 간격 수렴성, 정상 조건 비교를 확인한다. |

상태는 3329개 시점, 입력은 3328개 구간에 기록한다. 각 구간에서 일정한 각가속도로 각도와 각속도를 갱신한다. 회전 계산에는 구간 중간의 짐벌각과 회전 계수를 쓴다. 짐벌각은 양 끝점을 포함해 기록하며 요청각만 마지막 구간 값을 연장해 그린다.
