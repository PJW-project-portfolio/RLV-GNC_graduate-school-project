# Project 4 · 착륙 연소 자세 제어

재사용 발사체의 단일축 피치 자세를 고정 이득 PD와 추력에 따라 이득을 조정하는 PD로 추종한다. [4쪽 기술 보고서](reports/report.pdf)에서 모델, 그림 5개와 정량 비교표를 확인할 수 있다.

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

보고서 재생성에는 XeLaTeX, koTeX와 Apple SD Gothic Neo가 필요하다. 다른 환경에서는 reports/report.tex의 한글 글꼴을 변경한다. 실험 후 아래 명령으로 outputs/report.pdf를 생성한다. 본문 수치와 표는 고정되어 있으므로 실험 조건을 바꾸면 갱신해야 한다.

```sh
xelatex -halt-on-error -output-directory=outputs reports/report.tex
```

## Project 3 입력

기본 실험은 Project 3의 3자유도 ZEM/ZEV 추력 이력을 동쪽–수직 평면에 투영해 33.28초 동안 추종한다. 저장된 CSV로 실행할 수 있다. 제어 오차는 병진 운동과 유도기에 되먹임하지 않는다.

입력을 다시 만들 때만 rocket-guidance 커밋 9abc4a6을 준비하고 아래 경로를 해당 저장소 위치에 맞춘다. 이 명령은 data/zem_zev.csv를 갱신한다.

```sh
python -B -m src.export_p3 "../../Project 3/team-project/rocket-guidance"
```

## 결과

| 조건 | 고정형 RMS (°) | 가변형 RMS (°) |
|---|---:|---:|
| 정상 | 0.0938 | 0.0469 |
| 짐벌 한도 ±1.5° | 0.2356 | 0.2327 |
| 관성 30% 증가 | 0.1223 | 0.0623 |

가변형은 정상 조건에서 RMS를 50.0% 줄였다. 짐벌 한도를 좁히면 개선 폭은 1.2%이고 최대 절대 오차는 두 제어기 모두 1.254°다.

[구현과 과제 요구사항](docs/structure.md) · [선행 자료 선택 기록](docs/source-selection.md)
