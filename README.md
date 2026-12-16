# Project 4 · 착륙 연소 자세 제어

재사용 발사체의 단일축 피치 자세를 고정형 PD, 가변형 PD, LQR, MPC로 추종한다. [기술 보고서](reports/report.pdf)는 표지 1쪽, 본문 5쪽, 참고문헌 1쪽으로 구성되며 고정형 PD와 LQR을 비교한다. MPC 두 설정을 포함한 비교는 아래 결과와 [전체 지표](reports/comparison.csv)에 정리했다.

## 재현 방법

Python 3.12.13과 macOS에서 검증했다. 저장소 루트에서 실행한다.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m src.experiment
```

실행하면 outputs/에 그림 7개와 metrics.csv가 생성된다. [저장된 결과](reports/comparison.csv)와 비교할 수 있다. 포화율은 CSV에서 0~1, 보고서에서 %로 표시한다.

보고서 전용 실험은 아래 명령으로 실행한다. outputs/paper/에 벡터 그림 5개, 표 원본과 [보고서 지표](reports/metrics.csv)에 대응하는 CSV를 생성하고 가중치 비교 및 적분 간격 검증 결과를 출력한다. pdfLaTeX과 BibTeX으로 [참고문헌](reports/references.bib), 목차와 쪽 번호를 반영한 outputs/report.pdf를 생성한다. 실험 조건을 바꾸면 본문에 인용한 수치도 갱신한다.

```sh
python -m src.paper
python -m src.sensitivity
pdflatex -halt-on-error -output-directory=outputs reports/report.tex
bibtex outputs/report
pdflatex -halt-on-error -output-directory=outputs reports/report.tex
pdflatex -halt-on-error -output-directory=outputs reports/report.tex
```

[설계 변수 민감도 결과](reports/sensitivity.csv)는 `python -m src.sensitivity`로 outputs/paper/sensitivity.csv에 재생성한다. 기준 설정을 포함해 PD 7개와 LQR 10개 설정을 각각 세 조건에서 실행한다. b는 설계점만 바꾸고 실제 기체 이력은 유지한다. R 변경은 Q를 R로 나누어 구현했다. 각 값은 과제의 설계 가정이며 선행연구는 설계 방법과 비교 근거로 인용했다.

## Project 2 Team 3 기체 모델과 Project 3 유도 입력

기본 실험은 Project 3의 3자유도 ZEM/ZEV 추력 이력을 동쪽–수직 평면에 투영해 33.28초 동안 추종한다. Project 2 Team 3의 질량별 무게중심과 횡관성, 짐벌 지연(0.05초) 및 각속도 한도(20°/s)를 적용한다. 저장된 CSV로 실행할 수 있다. 제어 오차는 병진 운동과 유도기에 되먹임하지 않는다.

입력을 다시 만들 때만 rocket-guidance 커밋 9abc4a6과 Team 3 원본 ZIP을 준비하고 아래 경로를 해당 저장소 위치에 맞춘다. 순서대로 실행해 data/zem_zev.csv와 data/team3.csv를 갱신한다.

```sh
python -B -m src.export_p3 "../../Project 3/team-project/rocket-guidance"
python -B -m src.export_p2 "../../Project 3/P2_Team3Code.zip"
```

## 결과

| RMS 오차 (°) | 고정형 PD | 가변형 PD | LQR | MPC angle (각도) | MPC (각도·각속도) |
|---|---:|---:|---:|---:|---:|
| 정상 | 0.1977 | **0.1924** | 0.1960 | 0.1960 | 0.2037 |
| 짐벌 한도 ±1.5° | 0.9823 | 0.9868 | 0.9283 | **0.9134** | 0.9150 |
| 관성 30% 증가 | 0.2631 | **0.2586** | 0.2592 | 0.2592 | 0.2674 |

Project 4 지시서 4쪽은 MPC와 기존 솔버 사용을 허용한다. 내부 각속도 제한을 금지하는 조항은 없다. 6쪽의 세 실험에서 외부 서보와 초기 상태를 동일하게 유지했다.

| 조건 | 각도 포화 시간 (초), 기존 → 변경 | 한도 초과 속도 요구 횟수, 기존 → 변경 | 최대 절대 오차 (°), 기존 → 변경 |
|---|---:|---:|---:|
| 정상 | 0.98 → 0.63 | 25 → 0 | 1.1556 → 1.1859 |
| 짐벌 한도 ±1.5° | 9.35 → 9.31 | 3 → 0 | 2.9352 → 2.9394 |
| 관성 30% 증가 | 1.31 → 0.92 | 25 → 0 | 1.3833 → 1.4137 |

각도 포화 시간은 요청각이 한도에 도달하거나 초과한 시간이다(수치 허용 오차 1e-9 rad). 속도 요구는 매 구간 시작 시 각도 제한 후 서보가 요구하는 속도다. 실제 최고 각속도는 두 방식 모두 20°/s였다. 그래프 아래 패널은 구간 평균을 표시한다.

![정상 조건 초기 짐벌 명령과 응답](reports/mpc_rate.png)
![짐벌 제한 시 추종 오차](reports/limited.png)
![짐벌 제한 시 실제 짐벌각](reports/gimbal_comparison.png)

## LQR과 MPC 설계

[src/optimal.py](src/optimal.py)에서 두 제어기는 0.01초 주기와 동일한 설계 회전 계수(기준 이력의 최댓값)를 쓴다. 상태는 실제값에서 기준값을 뺀 피치각 오차, 각속도 오차, 실제 짐벌각이며 단위는 rad와 rad/s다. 현재 기준 각속도가 유지된다고 가정하며 미래 유도 이력은 읽지 않는다. 소각도 선형 모델에 짐벌 1차 지연을 포함하고 Q = diag(100, 16, 0), R = 1을 사용했다.

- LQR은 이산 Riccati 방정식의 해로 고정 이득을 계산한다. 서보가 요청각을 제한한다.
- 기존 MPC angle은 1.5초(150단계) 동안 요청각 상하한을 적용해 가속 투영경사법으로 이차계획 문제를 푼다. 종단 가중치는 LQR의 Riccati 해다.
- 기본 MPC는 모든 예측 단계에서 요청각 u와 구간 시작 시 실제 짐벌각 δ에 대해 |u − δ| ≤ τ × 20°/s = 1°를 추가로 적용한다. 구간 내 명령이 일정하므로 1차 서보의 속도 절댓값은 시작 시 가장 크다. 각도만 제한한 해가 이 조건을 만족하면 그대로 쓰고, 위반하면 OSQP로 두 제약을 함께 풀어 첫 명령만 적용한다.
- 이 방식은 서보가 속도 한도를 초과하는 명령을 받아 일정 속도로 움직이는 구간을 피한다. 초기 최대 구간 평균 속도는 1° × (1 − exp(−0.01/0.05)) / 0.01초 ≈ 18.13°/s다. 기존 방식은 같은 구간에 20°/s를 유지할 수 있어 초기 오차가 더 작다. 이 비교는 현재 가중치와 제어 주기에 한정된다.

적분 간격 검증에서는 각속도 제한 MPC의 제어 주기를 0.01초로 고정하고 적분 간격만 절반으로 줄인다. 정상 조건에서 제어 주기까지 절반으로 줄이면 평균 가용 속도가 달라져 RMS가 약 1.78% 변한다. 별도 다항식 회귀 예제는 서보가 없는 이상적 모델이므로 두 MPC 모두 각도 제약만 적용한다.

[구현과 과제 요구사항](docs/structure.md) · [선행 자료 선택 기록](docs/source-selection.md)
