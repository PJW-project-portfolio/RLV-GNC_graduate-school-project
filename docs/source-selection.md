# Project 4 선행 자료 선택 기록

## Project 3 · 2026-12-14

사용자가 지정한 기존 [rocket-guidance 저장소](https://github.com/juliusb828/rocket-guidance/tree/9abc4a6e48818bb069eaa036560435df60474107)의 로컬 main 커밋 9abc4a6을 사용했다. Project 3의 두 유도법 중 별도 최적화 솔버 없이 실행할 수 있는 ZEM/ZEV를 선택했다.

- guidance/compare_3dof.py의 항력 포함 ZEM/ZEV 설정에 맞춰 guidance/landing_3dof.py의 fly와 guidance/zem_zev.py의 zem_zev를 실행한다. 원본의 기본 engine=False를 유지한다.
- 원본 모델의 최종 위치와 속도 잔차 크기는 각각 2.13e-14 m, 2.51e-12 m/s였다. 이 값은 원본 질점 모델 실행 확인용이며 Project 4 제어 결과를 나타내지 않는다.
- data/zem_zev.csv에는 시간과 ENU 추력 성분과 질량을 저장한다. 0.02초 간격의 1665행이며 마지막 행은 직전 명령을 유지한다.
- src/guidance.py에서 atan2(동향, 상향)를 기체 목표각으로 근사한다. 추력 크기에는 북향 성분도 반영한다. 관성 30% 증가, 축소한 짐벌 한도와 초기 각속도는 Project 4 가정이다.
- 원본 코드를 수정하거나 복사하지 않았다. 원본에 포함된 simulator 모듈은 CSV 재생성에만 사용한다.

최초 독립 실행 버전(7dd7a3a)의 12초 다항식 입력은 회귀 테스트에만 남겨 두었다.

## Project 2 · Team 3 · 2026-12-14

사용자가 선택한 Project 3 폴더의 P2_Team3Code.zip 및 P2_Team3_Report.pdf(2026-11-10)를 사용했다. ZIP 전체나 그 안의 Git 기록은 가져오지 않는다. 원본을 재현할 때 src/export_p2.py에서 ZIP의 SHA-256을 검증한다.

- ZIP SHA-256은 93831d6a465faa012f66244219129ebd2ccd209aea634a2e4223216ab577ce74이다.
- 보고서 SHA-256은 75a6c34e5e95386ca3e4c07ff1d2f90baef5b512cafb6da38dbc0f9274f865c6이다.
- Project 3 질량 1665개에 원본 vehicle.cg_x와 dynamics.inertia_diagonal을 적용해 data/team3.csv에 모멘트 암과 횡관성을 저장했다. 짐벌면이 기체 좌표 원점이므로 무게중심 위치를 모멘트 암으로 쓴다. Team 3의 등가 원통과 추정 무게중심은 수업용 모델이다.
- 보고서 4.4절 식 (5)와 actuators.update_gimbal의 피치축 응답을 src/servo.py에 구현했다. 원본과 936개 조합을 절대 오차 1e-14 rad 이내에서 대조한다. 정상 한도는 ±6°, 속도 한도는 20°/s, 시정수는 0.05초다.
- 기본 실험은 저장된 두 CSV의 시간과 질량을 대조한다. Team 3의 전체 6자유도 비행과 항법 필터는 실행 범위에서 제외했다.
