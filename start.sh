#!/bin/bash
# 시험용 원클릭 시작: 도커 이미지 받기(온라인일 때) → 다른 컨테이너 끄기 → 우리 컨테이너 안에서 up.sh
# 사용: ./start.sh            (도커로 실행 - 시험 방식)
#       ./start.sh native     (도커 없이 바로 - 연습용)
WS="$(cd "$(dirname "$0")" && pwd)/ws_limo_humble"
IMG=eun1234/roboracer-limo:latest
if [ "$1" = native ]; then
  cd "$WS" && ./up.sh && exec bash
fi
if ! timeout 600 sudo docker pull $IMG; then                  # 온라인이면 최신 이미지로 갱신
  if sudo docker image inspect $IMG >/dev/null 2>&1; then     # 오프라인이어도 받아둔 이미지가 있으면 진행
    echo "[start] 이미지 받기 실패(Wi-Fi 꺼짐?) → 받아둔 이미지로 실행"
  else
    echo "[start] 이미지가 없음: Wi-Fi 켜고 다시 실행하세요"; exit 1
  fi
fi
# ---- 누가 쓰던 LIMO여도 깨끗하게: 다른 컨테이너 + 본체에서 돌던 ROS 프로그램 정리 ----
OTHERS=$(sudo docker ps -q); [ -n "$OTHERS" ] && sudo docker stop $OTHERS   # 다른 사람 컨테이너는 끄기만(삭제 X)
# 본체(도커 밖)에서 돌던 ROS 노드가 라이다·드라이버 포트를 잡고 있으면 우리 센서가 안 켜짐 → 종료
sudo pkill -f "ros2 (launch|run|bag)" 2>/dev/null
sudo pkill -f "/opt/ros/humble/(lib|bin)/" 2>/dev/null
sudo pkill -f "_ws/install/.*/lib/" 2>/dev/null
sudo pkill -f rviz2 2>/dev/null
ros2 daemon stop >/dev/null 2>&1; sleep 2
LEFT=$(pgrep -af "ros2|/opt/ros/|_ws/install" | grep -v -e pgrep -e start.sh)
[ -n "$LEFT" ] && echo "[start] 아직 남은 ROS 프로그램 (문제 생기면 재부팅):" && echo "$LEFT"
cd "$WS" && exec ./docker.sh
