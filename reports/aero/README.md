# 공력 모멘트 반영판

[영문 보고서](report_aero.pdf) · [12개 조건 비교표](metrics.csv) · [제어기 도식](loop.tex)

이 폴더에는 공력 모멘트 비교판의 원본과 PDF, 참고문헌, 그림, 표가 있다. 상위 폴더의 report.pdf와 report.tex는 기존 TVC 기준판이다. 본문의 Off와 On은 피치 공력 모멘트만 끄고 켠다. Project 3 병진 궤적의 항력은 공통이다.

저장된 그림으로 다시 조판하려면 저장소 루트에서 다음 명령을 실행한다. pdfLaTeX, TikZ와 BibTeX을 사용한다.

~~~sh
sh reports/aero/build.sh
~~~

그림과 표를 다시 만들려면 빌드 전에 프로젝트 가상환경에서 다음 명령을 실행한다.

~~~sh
python -m src.aero_paper
~~~

적분 간격 검증과 무공력 PD 감쇠비 비교는 각각 python -m src.compare_aero 및 python -m src.sensitivity로 재현한다. 조판 임시 파일은 outputs/aero_paper에 생성된다.
