# Project 4 선행 자료 선택 기록

## Project 3 · 2026-12-14

사용자가 지정한 기존 [rocket-guidance 저장소](https://github.com/juliusb828/rocket-guidance/tree/9abc4a6e48818bb069eaa036560435df60474107)의 로컬 main 커밋 9abc4a6을 사용했다. Project 3의 두 유도법 중 별도 최적화 솔버 없이 실행할 수 있는 ZEM/ZEV를 선택했다.

- guidance/compare_3dof.py의 항력 포함 ZEM/ZEV 설정에 맞춰 guidance/landing_3dof.py의 fly와 guidance/zem_zev.py의 zem_zev를 실행한다. 원본의 기본 engine=False를 유지한다.
- 원본 모델의 최종 위치와 속도 잔차 크기는 각각 2.13e-14 m, 2.51e-12 m/s였다. 이 값은 원본 질점 모델 실행 확인용이며 Project 4 제어 결과를 나타내지 않는다.
- data/zem_zev.csv에는 시간과 ENU 추력 성분만 저장한다. 0.02초 간격의 1665행이며 마지막 행은 직전 명령을 유지한다.
- src/guidance.py에서 atan2(동향, 상향)를 기체 목표각으로 근사한다. 추력 크기에는 북향 성분도 반영한다. 최대 추력에서의 회전 계수, 관성 변화, 짐벌 한도와 초기 각속도는 Project 4 가정이다.
- 원본 코드를 수정하거나 복사하지 않았다. 원본에 포함된 simulator 모듈은 CSV 재생성에만 사용한다. Project 2 별도 팀과 버전은 미정이다.

최초 독립 실행 버전(7dd7a3a)의 12초 다항식 입력은 회귀 테스트에만 남겨 두었다.
