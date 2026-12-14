#!/bin/bash
# 로봇 준비: 센서 → 드라이버(+odom TF) → 위치추정 → 안전 게이트 → 컨트롤러 → rviz
# (전부 백그라운드, 로그는 /tmp/limo_*.log)
cd "$(dirname "$0")"; source ./config.sh
source /opt/ros/humble/setup.bash
for ws in ~/wego_ws/install /home/wego/wego_ws/install /home/agilex/Documents/limo_basic_ws/install; do
  [ -f $ws/setup.bash ] && source $ws/setup.bash && echo "[up] 워크스페이스: $ws"
done
[ "$(whoami)" = wego ] && export ROS_LOCALHOST_ONLY=1 || export ROS_LOCALHOST_ONLY=0
L=/tmp/limo
bg() { local log=$1; shift; nohup "$@" > ${L}_$log.log 2>&1 & }
./down.sh >/dev/null 2>&1; sleep 1

echo "[up] 1/5 센서 켜는 중 (15초)"
bg bringup ros2 launch wego teleop_launch.py
sleep 15
pkill -f astra >/dev/null 2>&1   # 카메라는 주행에 안 씀 → 꺼서 부담 줄이기 (rviz 안정)
ros2 daemon stop >/dev/null 2>&1

if timeout 30 ros2 topic echo /odom --once >/dev/null 2>&1; then
  echo "[up] 2/5 /odom 정상 → 드라이버 그대로"
elif ros2 pkg executables limo_base | grep -q limo_ackerman_base; then
  echo "[up] 2/5 /odom 없음 → 애커만 드라이버로 교체"
  if [ -e /dev/ttylimo ]; then PORT=ttylimo; else PORT=ttyTHS1; fi
  pkill -f "lib/limo_base/limo_base"; pkill -f ekf_node; sleep 1
  bg driver ros2 run limo_base limo_ackerman_base --ros-args -r __ns:=/limo -p port_name:=$PORT \
    -p odom_frame:=odom -p base_frame:=base_link -p pub_odom_tf:=true -p control_rate:=50
  sleep 4
else
  echo "[up] 2/5 /odom 없음 (LIMO 1: 원래 드라이버 유지)  !!! ros2 topic list 확인 !!!"
fi
ACK=$(ros2 topic info /limo/ack_cmd 2>/dev/null | awk '/Subscription count/{print $3}')
if [ "${ACK:-0}" != "0" ] || pgrep -f limo_ackerman_base >/dev/null; then bg cmd2ack python3 cmd2ack.py; echo "[up]     /cmd_vel → /limo/ack_cmd 변환 켬"; fi
# 드라이버가 /odom 토픽만 내고 odom→base_link TF를 안 보내는 로봇이면 직접 보냄
if ! timeout 5 ros2 topic echo /tf 2>/dev/null | grep -q "frame_id: odom"; then
  bg odomtf python3 odom_tf.py; echo "[up]     odom TF 없음 → odom_tf.py로 직접 발행"; sleep 2
fi

CM=$(timeout 10 ros2 topic echo /limo_status --once 2>/dev/null | awk '/control_mode/{print $2}')
echo "[up] 3/5 control_mode = ${CM:-?}  (1이어야 코드로 주행 가능)"
[ "$CM" != "1" ] && echo "    !!! 리모컨 켜고 레버 위치 바꾼 뒤 ./check.sh 로 다시 확인 !!!"

bg clock python3 clock_pub.py
echo "[up] 4/5 위치추정 (지도: $MAP)"
[ -f "$MAP" ] || echo "    !!! 지도 파일 없음: $MAP  (maps/에 넣고 config.sh의 MAP= 확인) !!!"
bg loc ros2 launch nav2_bringup localization_launch.py map:=$PWD/$MAP \
  params_file:=$PWD/nav2_params.yaml use_sim_time:=false
sleep 8
timeout 30 ros2 run nav2_util lifecycle_bringup map_server amcl > ${L}_lifecycle.log 2>&1
bg relay python3 map_relay.py   # rviz에는 켜진 뒤 6초 지나서 지도를 줌 (켜지자마자 받으면 꺼지는 문제)

echo "[up] 5/5 안전 게이트 + 컨트롤러"
bg gate python3 safety_gate.py
bg controller python3 controller.py
for i in $(seq 120); do grep -q "준비 완료" ${L}_controller.log && break; sleep 1; done
grep -q "준비 완료" ${L}_gate.log || echo "    !!! 안전 게이트 확인 필요: tail ${L}_gate.log (이게 없으면 차가 안 움직임) !!!"
if grep -q "준비 완료" ${L}_controller.log; then
  if [ -n "$DISPLAY" ]; then
    bg rviz rviz2 -d my.rviz; sleep 12
    if ! pgrep -f "rviz2 -d" >/dev/null; then
      echo "[up]     !!! rviz가 꺼짐: tail ${L}_rviz.log 확인 후 ./rviz.sh 로 다시 켜기 !!!"
    fi
  fi
  echo "[up] ===== 완료 =====  rviz에서 2D Pose Estimate 찍고 → ./race.sh"
else
  echo "[up] 컨트롤러 확인 필요: tail ${L}_controller.log"
fi
