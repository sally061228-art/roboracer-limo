# ===== 시험 날 여기만 고치면 됨 =====
MAP=maps/p1g.yaml          # 조교 지도(pgm+yaml)를 maps/에 넣고 이 이름 바꾸기
LAPS=30                    # 사실상 계속 돎 (한 바퀴 약 11 m × 30 = 경기 10분 이상, 끝나면 조이스틱으로 정지)
MAX_SPEED=0.70             # 최고 속도 [m/s] (직선·완만한 곳. 장애물 근처는 SLOW_SPEED)
SLOW_SPEED=0.40            # 장애물 근처 속도 [m/s]
MIN_LOOP=8.0               # 한 바퀴 경로가 이보다 짧으면 잘못 계산된 것으로 보고 다시 (p1g 트랙 한 바퀴 약 10.4 m)
export ROS_DOMAIN_ID=28
