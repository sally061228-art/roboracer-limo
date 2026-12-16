# 스마트모빌리티공학실험1 기말 실행 방법 — 12253428 김솔잎

- 코드: https://github.com/sally061228-art/roboracer-limo (ws_limo_humble)
- 도커 이미지: eun1234/roboracer-limo:latest (조교 이미지 yspark98/limo1_humble 기반 + Nav2, arm64)
- 코드 폴더는 컨테이너에 그대로 연결되므로, 코드만 바뀌면 이미지를 다시 받을 필요 없음

## 1. 준비 (경기 30분 전, Wi-Fi 켠 상태, LIMO 화면 터미널)
```
cd ~ && git clone https://github.com/sally061228-art/roboracer-limo.git && cd roboracer-limo && ./start.sh
```
- start.sh: 이미지 받기 → 다른 컨테이너 끄기 → 우리 컨테이너 안에서 up.sh
- up.sh: 센서·드라이버·odom TF·위치추정·안전 게이트·컨트롤러·rviz 자동 실행 (control_mode=1 확인)
- 조교 지도: `ws_limo_humble/maps/`에 pgm+yaml 넣고 `config.sh`의 `MAP=` 수정 → 컨테이너 터미널에서 `./up.sh` 다시 실행
- 확인 후 **Wi-Fi 끄기**. 이후 다시 켤 때도 `./start.sh` (받아둔 이미지로 실행됨)

## 2. 출발
rviz에서 2D Pose Estimate로 출발 위치 지정 → `./race.sh` → "Enter를 누르면 출발" 표시
→ 출발 신호에 **Enter** (이후 키보드·마우스 사용 없음, 비상 정지는 조이스틱 레버)

## 3. 동작
- 지도 기반 위치추정(AMCL) → A* + Elastic Band 글로벌 경로
- 정적 장애물: 라이다로 지도에 없는 물체 감지 → A* + E-Band 로컬 우회 경로
- 동적 장애물(상대 차량): 안전 게이트가 진행 방향 호 위의 물체를 검사해 감속/정지 (추돌 방지)
- Regulated Pure Pursuit 추종, 8바퀴 연속 주행, E-stop 등으로 끊기면 1초 뒤 자동 재개
- 종료: `./down.sh`  /  상태 확인: `./check.sh` (컨테이너 안에서)
