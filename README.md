# Project 4 · 착륙 연소 자세 제어

재사용 발사체의 단일축 피치 자세를 고정 이득 PD와 추력과 질량에 따라 이득을 조정하는 PD로 추종한다. [5쪽 기술 보고서](reports/report.pdf)에서 모델, 그림 5개와 정량 비교표를 확인할 수 있다.

## 재현 방법

Python 3.12.13과 macOS에서 검증했다. 저장소 루트에서 실행한다.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m src.experiment
```

실행하면 outputs/에 그림 5개와 metrics.csv가 생성된다. [저장된 결과](reports/metrics.csv)와 비교할 수 있다. 포화율은 CSV에서 0~1, 보고서에서 %로 표시한다.

보고서 재생성에는 XeLaTeX, koTeX와 UnBatang 글꼴(TeX Live의 unfonts-core)이 필요하다. 목차와 그림 참조를 반영하기 위해 실험 후 XeLaTeX을 두 번 실행하여 outputs/report.pdf를 생성한다. 본문 수치와 표는 고정되어 있으므로 실험 조건을 바꾸면 갱신해야 한다.

```sh
xelatex -halt-on-error -output-directory=outputs reports/report.tex
xelatex -halt-on-error -output-directory=outputs reports/report.tex
```

## Project 2 Team 3 기체 모델과 Project 3 유도 입력

기본 실험은 Project 3의 3자유도 ZEM/ZEV 추력 이력을 동쪽–수직 평면에 투영해 33.28초 동안 추종한다. Project 2 Team 3의 질량별 무게중심과 횡관성, 짐벌 지연(0.05초) 및 각속도 한도(20°/s)를 적용한다. 저장된 CSV로 실행할 수 있다. 제어 오차는 병진 운동과 유도기에 되먹임하지 않는다.

입력을 다시 만들 때만 rocket-guidance 커밋 9abc4a6과 Team 3 원본 ZIP을 준비하고 아래 경로를 해당 저장소 위치에 맞춘다. 순서대로 실행해 data/zem_zev.csv와 data/team3.csv를 갱신한다.

```sh
python -B -m src.export_p3 "../../Project 3/team-project/rocket-guidance"
python -B -m src.export_p2 "../../Project 3/P2_Team3Code.zip"
```

## 결과

| 조건 | 고정형 RMS (°) | 가변형 RMS (°) |
|---|---:|---:|
| 정상 | 0.1977 | 0.1924 |
| 짐벌 한도 ±1.5° | 0.9823 | 0.9868 |
| 관성 30% 증가 | 0.2631 | 0.2586 |

가변형은 정상 조건에서 RMS를 2.7% 줄였다. 짐벌 한도를 좁히면 가변형 RMS가 0.46% 높고 최대 절대 오차는 두 제어기 모두 2.935°다.

[구현과 과제 요구사항](docs/structure.md) · [선행 자료 선택 기록](docs/source-selection.md)
