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

## 결과

| 조건 | 고정형 RMS (°) | 가변형 RMS (°) |
|---|---:|---:|
| 정상 | 0.368 | 0.183 |
| 짐벌 한도 ±1.5° | 4.063 | 3.750 |
| 관성 30% 증가 | 0.512 | 0.246 |

가변형은 정상 조건에서 RMS를 50.3% 줄였다. 짐벌 한도를 좁히면 가변형은 12초 중 9.22초간 포화되며 종료 시 절대 오차가 고정형보다 크다.

[구현과 과제 요구사항](docs/structure.md) · [선행 자료 선택 기록](docs/source-selection.md)
