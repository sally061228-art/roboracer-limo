#!/bin/bash
# 우리 도커 이미지로 컨테이너를 켜고 그 안에서 up.sh 실행 (PRO / LIMO 1 공통)
# 홈 폴더 전체를 같은 경로로 연결 → 로봇 드라이버 워크스페이스(~/wego_ws 등)와 레포를 컨테이너에서 그대로 씀
xhost +local: >/dev/null 2>&1
DIR=$(cd "$(dirname "$0")" && pwd)
sudo docker run -it --rm --name race --network host --ipc host --privileged \
  -v /dev:/dev -v $HOME:$HOME -e HOME=/root \
  -e ROS_DOMAIN_ID=28 -e ROS_LOCALHOST_ONLY=0 -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -w "$DIR" eun1234/roboracer-limo:latest \
  bash -c "echo 'export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0; source /opt/ros/humble/setup.bash' >> ~/.bashrc; ./up.sh; exec bash"
