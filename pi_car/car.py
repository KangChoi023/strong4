"""
모듈이름: car.py
역할:
    파이카(AGV) 주행 프로세스. 주행 동작은 car_control_align_turn_ver12.py(센서로 끝나는 회전)를 그대로 따른다.
      - 라인트레이싱(DRIVE/STEER), 교차로 확인·중심 맞추기(J_VERIFY/J_APPROACH)
      - 교차로 정렬(J_ALIGN), 회전 전 정지(J_PRE_TURN), 센서 확인 회전(J_TURN: LEAVE -> SEEK), 안정화(J_SETTLE)
      - 직선 후진(R_DRIVE), 교차로 후진 통과(R_EXIT), 회전·후진 시간 초과 시 자체 정지
    관제 통신(MQTT 규약 v0.7)은 control_mqtt, 경로 실행 판단은 route_exec가 맡고
    이 파일은 훅 3곳(메인 루프의 route_exec.tick, 교차로 확인 시 route_exec.on_junction_confirmed,
    교차로 중심 도착 시 route_exec.on_junction)만 둔다.
    전방 안전 감시(카메라 + ONNX)는 상시 실행되는 live_cam.py가 담당하고, 로컬 소켓(safety_link.RemoteSafety)으로
    받은 결과로 비상정지(estop_active)를 결정한다. 감시 결과가 1초 넘게 끊기면 전진을 막는다 (후진은 허용).
주요구성:
    - [상수구역 0~3-3] : 상태 이름, 주행·교차로·정렬·회전·후진 출력, 관제 통신, 비상정지 설정
    - 보조 함수         : 센서 보정/분류, 출력 제한
    - Car               : 상태 머신 + 모터 출력 + 교차로 행동(run_junction_command) + 전방 비상정지(타이머 동결)
    - main()            : 센서 -> 키보드 -> route_exec.tick -> 비상정지 -> 상태별 실행 루프 (0.004초 주기)
연동모듈:
    - motor.Ordinary_Car, infrared.Infrared : Freenove 하드웨어 라이브러리
    - control_mqtt.cmd_receiver / status_reporter : 명령 수신(agv/control/cmd), 상태 보고(agv/car/status)
    - route_exec : 수락·거부 판단, start_cmd·교차로 행동 실행, 보고 상태(MOVING/STOP)
    - safety_link.RemoteSafety : live_cam.py(상시 전방 감시 프로세스)의 침입 여부 수신, 구동 방향 송신

실행 (pi_car 폴더에서, live_cam.py를 먼저 켜 둔 상태로):
    python3 live_cam.py &                # 상시 전방 감시 + 웹 8000 (별도 프로세스)
    python3 car.py                       # 관제 통신 + 전방 비상정지
    python3 car.py --no-net              # 키보드만 (관제 없이, w/x/a/d/s/q)
    python3 car.py --no-safety           # 전방 비상정지 끄기 (live_cam.py 없이 테스트)

[2026-12-07] car_control_align_turn_ver12.py 를 MQTT 규약 v0.7 시스템에 통합 (원본은 수정하지 않고 보관).
             이전 주행 코드 car_control_mqtt.py(car2-volt 기반)도 그대로 남아 있음.
"""

import argparse
import logging
import select
import sys
import termios
import threading
import time
import traceback
import tty

from motor import Ordinary_Car
from infrared import Infrared

import route_exec
from control_mqtt import cmd_receiver, status_reporter
from safety_link import SAFETY_STALE_TIMEOUT, RemoteSafety

# ==========================================
# 0. 상태 머신 정의
# ==========================================
#
#  car_control_mqtt_ver1.py 에서 통신(MQTT)을 빼고,
#  교차로 동작을 '시간'이 아니라 '센서 확인'으로 끝나게 바꾼 버전.
#  교차로에서의 판단은 키보드(w/a/d/x)로 한다.
#  [car.py] 위 ver12 에 관제 경로(route_exec: S/L/R/B = w/a/d/x)와 전방 비상정지(live_cam.py)를 연결함
#           (원본: car_control_align_turn_ver12.py)
#
#  [ver2] car_control_align_turn.py 에서 바꾼 점
#    - 센서 확인 주기 0.02 -> 0.01초 (교차로 7 을 더 일찍 알아채서 놓치는 경우 줄이기)
#    - 출력 변화 제한을 반으로 (주기가 반이 되어도 초당 출력 변화 속도는 그대로 유지)
#    - 상태 로그에 실제 반복 주기(LOOP 평균/최대, ms) 표시
#    - 회전의 전진 보정 / 역회전 보정 제거 (양쪽 바퀴 같은 크기로 제자리 회전)
#    - 회전 SEEK 는 라인이 가운데 센서에만 있을 때(2) 정지 (덜 돈 채로 멈추던 문제)
#    - 회전 SEEK 감속: 다음 팔이 끝 센서에 보이면 1단계, 가운데까지 걸치면 2단계 감속
#    - 라인트레이싱 조향을 부드럽게 (STEER_PROFILE)
#    - 제자리 회전 때 역회전 바퀴를 조금 더 세게 (SPIN_REVERSE_EXTRA, 앞으로 밀리지 않게)
#    - 교차로 인식 잠금 해제 타이머가 라인 놓침(0)으로 리셋되지 않게 (노드를 그냥 지나치던 문제)
#
#  [ver3] ver2 에서 바꾼 점
#    - 교차로 확인(J_VERIFY) 중 7 이 아닌 값이 잠깐 나와도 바로 '교차로 아님'으로 보지 않음
#      7 이 아닌 값이 JUNCTION_FALSE_TIME 동안 계속될 때만 교차로 아님
#      (노드 경계에서 센서가 깜빡여 교차로를 놓치던 문제. 라인트레이싱 조향에는 영향 없음)
#
#  [ver4] ver3 에서 바꾼 점 (좌회전 후 같은 노드로 되돌아와 180도 돈 사고 대응)
#    - 회전 후 정렬에서는 센서가 7 이어도 '조금 전진'하지 않고 계속 회전해서 라인을 찾음
#      (회전 후의 7 은 '덜 갔다'가 아니라 센서가 노드를 스치는 것. 전진하면 위치가 더 틀어짐)
#    - 교차로를 떠난 뒤 JUNCTION_MIN_GAP_TIME 동안은 다음 교차로를 인식하지 않음
#      (라인을 놓치고 돌다가 방금 떠난 노드를 새 교차로로 잡는 것 방지)
#
#  [ver5] ver4 에서 바꾼 점
#    - 라인트레이싱 HARD(라인을 많이 벗어남, 4/1) 조향을 더 강하게
#      안쪽 앞바퀴를 살짝 역회전시켜 '앞으로 덜 가면서 더 많이 돌게' 함
#      (라인에서 멀어지기 전에 방향부터 바로잡아, 크게 돌다가 다음 노드에 비스듬히 들어가는 것 줄이기)
#    - 회전 전 정렬이 끝나면 0 으로 잠깐 멈춘 뒤(J_PRE_TURN) 회전 시작
#      (정렬 중 움직임의 관성이 회전에 섞여 같은 출력에 매번 다른 회전이 나오던 문제)
#    - 라인트레이싱 중 바퀴 출력이 정확히 0 이면 1 로 바꿔 보냄 (DRIVE_COAST_VALUE)
#      motor.py 가 0 을 브레이크로 처리해서 HARD/SEARCH 때 안쪽 바퀴가 잠겨 덜컥거리던 문제
#
#  [ver6] ver5 에서 바꾼 점 (작은 노드(다이아몬드 R=4.0)를 쓰기 위한 준비)
#    - 직진 속도 400 -> 300 (곧게 진입 + 교차로에서 멈출 때 덜 밀림 -> 7 을 놓치지 않음)
#    - 직진 출발 보정 시간 0.1 -> 0.15초 (300 은 멈춘 바퀴를 출발시키지 못할 수 있음)
#    - 센서 주기 0.01 -> 0.004초, 출력 변화 제한 200/150 -> 80/60 (초당 변화 속도는 같음)
#    - 정렬을 직진 전 / 회전 전 / 회전 후 각각 켜고 끌 수 있게 (ALIGN_BEFORE_STRAIGHT 등)
#      정렬은 센서가 차 앞쪽에 있어서 '옆으로 비껴 선 것'을 '기울어진 것'으로 착각해
#      곧은 차를 오히려 비틀 수 있음 -> 직진 전 정렬은 기본으로 끔
#
#  [ver7] ver6 에서 바꾼 점
#    - 직진 속도 300 -> 350
#      조향 값(STEER_PROFILE)은 ver6 그대로 (4바퀴 평균 약 300 -> 조향할 때 직진보다 살짝 느려짐)
#      라인 놓침 직진 탐색(SEARCH_FORWARD_SPEED 350)은 직진과 같아져서 그대로
#      교차로 approach 300 / 0.4 -> 0.27초. 노드에 더 빨리 들어와 멈출 때 더 밀리므로
#      (아직 노드 중심을 지나치면 더 줄이고, 덜 가면 늘릴 것)
#    - 회전 LEAVE 중 직진 팔을 지난 뒤 노드(7)가 나오면 '직진 팔을 벗어남'으로 인정
#      (직진 팔 -> 노드 -> 목표 팔을 끊김 없이 밟아 LEAVE 가 안 끝나고 목표 팔을 지나치던 문제)
#    - 출발 보정을 조향 출발(센서 6/3/4/1)에도 적용 (예전에는 센서 2 일 때만)
#      SOFT 를 낮춘 뒤 센서가 옆일 때 멈춘 상태에서 출발을 못 하던 문제
#
#  [ver8] ver7 에서 바꾼 점 (마름모 노드를 없애고 선만 교차하는 노드로 바꿈)
#    - 회전 LEAVE 의 '직진 팔을 지난 뒤 7 이면 벗어남으로 인정' 규칙 롤백
#      (마름모를 밟아 목표 팔을 지나치는 문제 대응용이었는데, 마름모가 없어져 불필요하고 회전을 방해함)
#      -> LEAVE 는 다시 '가운데 센서가 꺼질 때까지'
#    - 교차로 approach 시간 0.27 -> 0.2초 (마름모가 없어진 만큼 덜 가도 노드 중심)
#    - 조향을 '바깥 = 직진 속도, 안쪽만 감속' 방식으로 (SOFT 안쪽 200, HARD 안쪽 50)
#      HARD 때 바깥으로 나가고 과하게 빨라지던 문제
#    - 라인 놓침 탐색(SEARCH)도 바깥 350 / 안쪽 앞뒤 -300 으로 (급발진 방지, 제자리 회전)
#
#  [ver9] ver8 에서 바꾼 점
#    - 라인트레이싱 출력 변화 제한을 크게 완화 (FRONT/REAR_SLEW_STEP 80/60 -> 180/180)
#      SOFT -> HARD 처럼 짧은 순간의 조향 변화와 출발 부스트(800)가 바로 반영되게
#
#  [ver10] ver9 에서 바꾼 점
#    - 라인트레이싱 중 바퀴 회전 방향이 바뀌는 순간 0.06초 동안 새 방향으로 1000 (FLIP_BOOST)
#      SOFT(안쪽 정회전) <-> HARD(안쪽 역회전)를 오갈 때 안쪽 바퀴가 어느 쪽으로도 못 돌고 멈추던 문제
#    - 조향 값은 ver9 시험값(안쪽 전부 300) 이전의 역회전 값으로 되돌림
#
#  [ver11] ver10 에서 바꾼 점 (후진)
#    - 후진 출발 보정 (REVERSE_START_BOOST): 멈춘 상태에서 후진을 시작할 때 0.15초 동안 800
#      직진 출발 보정과 같은 방식 (조향 중이어도 4바퀴에 같은 값을 더함). 후진 통과(R_EXIT) 출발에도 적용
#    - 같은 x 키라도 차 위치에 따라 다르게 동작
#        섹터(경로) 위 (IR != 7) -> 다음 교차로를 만날 때까지 후진 후 정지
#        교차로 위 (IR == 7, 또는 교차로 대기 J_HOLD) -> 이 교차로를 빠져나간 뒤 그 이전 노드까지 후진
#      (ver10 은 정지 상태에서 IR=7 일 때 x 를 누르면 지금 서 있는 교차로를 바로 다시 인식해 멈췄음)
#
#  [ver12] ver11 마지막 상태 그대로에서 시작 (후진 속도 300, 후진 조향 B안, 전진 위치 맞춤 0.33)
#
#  [라인트레이싱 상태] - ver1 과 동일
#
#    IR == 2       -> DRIVE : 정상 직진
#    IR == 7       -> 교차로 시퀀스 진입 (정지)
#    그 외 전부    -> STEER : 좌우 차등 조향
#
#  [교차로 시퀀스]
#
#    J_VERIFY -> J_APPROACH -> J_HOLD --(w)--> J_ALIGN -> 라인트레이싱
#                                     --(a/d)-> J_ALIGN -> J_PRE_TURN -> J_TURN -> J_SETTLE -> 라인트레이싱
#                                     --(x)--> R_EXIT -> R_DRIVE / R_STEER
#
#    J_ALIGN : 직진 팔에 차 방향을 맞춤 (기울어 들어온 각도 제거)
#              7   -> 아직 노드 위 -> 앞으로 조금 전진
#              4/6 -> 라인이 왼쪽  -> 천천히 왼쪽으로 회전
#              1/3 -> 라인이 오른쪽 -> 천천히 오른쪽으로 회전
#              2   -> 정렬 완료
#    J_TURN  : LEAVE - 가운데 센서가 꺼질 때까지 회전 (직진 팔을 벗어남)
#              SEEK  - 가운데 센서가 다시 켜지는 순간 정지 (목표 팔 도착)
#              -> 시간이 아니라 센서로 끝나므로 배터리·바닥 상태 영향이 적음
#
#  [후진 라인트레이싱] - ver1 과 동일 (x 키)
#
#  [교차로 대기(J_HOLD) 키]
#    w = 직진 / x = 후진 (이 교차로를 빠져나가 이전 노드까지) / a = 좌회전 / d = 우회전
#
#  STOP : 정지 (시작 대기 / s 키 / 회전 시간 초과)
#
#  센서 비트 (REVERSE_SENSOR 보정 후)
#    4 = 왼쪽(100), 2 = 가운데(010), 1 = 오른쪽(001)

ST_STOP = "STOP"
ST_DRIVE = "DRIVE"
ST_STEER = "STEER"
ST_J_VERIFY = "J_VERIFY"
ST_J_APPROACH = "J_APPROACH"
ST_J_HOLD = "J_HOLD"
ST_J_ALIGN = "J_ALIGN"
ST_J_TURN = "J_TURN"
ST_J_SETTLE = "J_SETTLE"
ST_J_PRE_TURN = "J_PRE_TURN"
# 회전 전 정렬 후 잠깐 정지 (ver5)
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"

FOLLOW_STATES = (ST_DRIVE, ST_STEER)
REVERSE_STATES = (ST_R_DRIVE, ST_R_STEER)
# 센서값 분류 결과
EV_DRIVE = "DRIVE"
EV_JUNCTION = "JUNCTION"
EV_STEER = "STEER"

# 조향 단계
LV_NONE = "NONE"        # 조향 없음 (직진)
LV_SOFT = "SOFT"        # 약한 조향 (IR 4 / 1)
LV_HARD = "HARD"        # 강한 조향 (IR 6 / 3)
LV_SEARCH = "SEARCH"    # 라인 놓침 (IR 0) 탐색


# ==========================================
# 1. 주행 출력 설정
# ==========================================

# DRIVE (IR=2): 4바퀴 동일
FORWARD_SPEED = 350
# 직진 속도 (ver1 은 450, ver5 는 400, ver6 은 300). 출발은 아래 출발 보정이 맡으므로 낮게
# ver7: 300 -> 350

START_BOOST_SPEED = 800
# 멈춘 상태에서 라인트레이싱을 시작할 때 처음 잠깐만 쓰는 직진 출력 (car2.py 와 같은 값)
# 350 처럼 낮은 출력은 멈춘 바퀴를 출발시키지 못할 수 있어서 필요
START_BOOST_TIME = 0.15
# 직진 출발 보정 시간 (초). ver6: 직진 300 에 맞춰 0.1 -> 0.15

# STEER 프로파일: (앞-안쪽, 앞-바깥쪽, 뒤-안쪽, 뒤-바깥쪽)
#   좌회전 -> 안쪽 = 왼쪽 바퀴, 바깥쪽 = 오른쪽 바퀴
#   우회전 -> 반대
#
#   [헛돌기 대책]
#   - 바깥쪽 뒷바퀴도 같이 밀어준다 (좌회전이면 오른쪽 뒷바퀴 가속)
#     -> 회전력이 앞바퀴 한 개에 몰리지 않고 바깥쪽 앞/뒤 두 바퀴로 분산
#   - 안쪽 앞바퀴는 역회전 대신 저속 정회전
#     -> 역회전은 차를 그 자리에 세우는 힘이 커서 바닥에서 쉽게 헛돔
#   - 바깥쪽 앞바퀴 최대값을 낮춤 (한 바퀴에 큰 토크 = 미끄러짐)
STEER_PROFILE = {
    #            앞in  앞out  뒤in  뒤out
    LV_SOFT:   (350,  550,   350,  550),
    # ver12: SOFT 뒤 안쪽 200 -> 350
    LV_HARD:   (-900, 550,   -900, 550),
    LV_SEARCH: (-1050, 550,  -1050, 550),
}
# ver2: 직진 400 기준으로 조향을 부드럽게 (휙휙 꺾여서 직진을 못 잡던 문제)
#   SOFT 좌우 차이 600 -> 약 250 (살짝 벗어났을 때는 살짝만)
#   HARD 좌우 차이 1050 -> 약 750 (많이 벗어났을 때는 확실히 돌아오게)
#   SEARCH 는 그대로 (라인을 놓쳤을 때는 세게 찾아야 함)
#   이전 값: SOFT (150, 750, 150, 650) / HARD (-100, 950, 0, 850)
# ver5: HARD 를 (50, 800, 50, 700) -> (-200, 900, 0, 800)
#   앞 안쪽 -200(살짝 역회전)으로 회전력을 키우고 평균 전진은 약간 줄임 -> 같은 거리에서 더 많이 돎
#   뒤 안쪽은 0 (REAR_MIN_SPEED 때문에 음수를 넣어도 0 으로 바뀜)
#   라인에 돌아온 뒤 반대편으로 크게 넘어가면 앞 바깥(900)을 줄이기
# ver6: HARD 바깥 바퀴를 150 씩 줄임 (-200, 900, 0, 800) -> (-200, 750, 0, 650)
#   직진 300 에 비해 HARD 가 너무 세고 빨라짐 (4바퀴 평균 375 -> 약 300, 직진과 같아짐)
# ver8: HARD 바깥 바퀴를 다시 150 씩 줄임 (-200, 750, 0, 650) -> (-200, 600, 0, 500)
#   HARD 때 바깥으로 크게 나가고 속도가 과함 -> 4바퀴 평균 약 225 (직진 350 보다 느리게)
#   좌우 차이 앞 800 / 뒤 500 으로 여전히 SOFT(250/200)보다 훨씬 셈
# ver8: 바깥 바퀴는 직진(350)과 같게 두고 안쪽만 줄이는 방식으로 변경 (12/4)
#   SOFT (175, 425, 200, 400) -> (200, 350, 200, 350)
#   HARD (-200, 600, 0, 500) -> (50, 350, 50, 350)
#   조향할 때 직진보다 빨라지지 않음. 라인으로 못 돌아오면 안쪽을 더 낮출 것
#   직진 속도를 바꾸면 바깥 값(350)도 같이 바꿀 것
# ver8: SOFT (200, 350, 200, 350) -> (300, 400, 300, 400), HARD (50, 350, 50, 350) -> (150, 550, 150, 550) (12/4)
#   4바퀴 평균이 둘 다 350 (직진과 같음). 좌우 차이 SOFT 100 / HARD 400
# ver8: SOFT -> (100, 600, 100, 600), HARD -> (10, 750, 10, 750) (12/4)
#   평균 SOFT 350 / HARD 380. 좌우 차이 SOFT 500 / HARD 740
# ver9: SOFT -> (0, 600, 0, 600), HARD -> (-200, 600, -200, 600) (12/4)
#   SOFT 안쪽 0 은 실제로 1(브레이크 없이 굴러감), HARD 안쪽은 앞뒤 모두 역회전
#   좌우 차이 SOFT 600 / HARD 800. 바깥은 둘 다 600
# ver9: SOFT 안쪽 0 -> 200 (좌우 차이 400)
# ver9: SEARCH 바깥 350 -> 600 (SOFT/HARD 와 같게. HARD 에서 SEARCH 로 넘어갈 때 느려지지 않게)
# ver9: SOFT / HARD / SEARCH 바깥 바퀴 600 -> 500 (12/4)
# ver9: 바깥 바퀴 500 -> 540, HARD 안쪽 -200 -> -300, SEARCH 안쪽 -300 -> -450 (12/4)
# ver9: 바깥 바퀴 540 -> 500, HARD 안쪽 -300 -> -400, SEARCH 안쪽 -450 -> -550 (12/4)
# ver9: HARD 안쪽 -400 -> -500 (12/4, 안쪽과 바깥 크기가 같아 제자리 회전에 가까움)
# ver9: SOFT 앞 안쪽 200 -> 350 (뒤 안쪽은 200 그대로), 바깥 바퀴 전체 500 -> 550 (12/4)
# ver9: HARD 안쪽 -500 -> -900, SEARCH 안쪽 -550 -> -1050 (12/4)
#   -500 대는 역회전 바퀴가 실제로 안 돌았음 (오늘 측정: 역회전은 -800 도 버거움)
#   안쪽이 바깥보다 세서 회전하며 뒤로 밀리면 안쪽을 줄일 것
# ver9 (12/4 시험): 안쪽 전부 300 (역회전 없음), 바깥 SOFT 600 / HARD 900 / SEARCH 1100
#   이전 값: SOFT (350, 550, 200, 550) / HARD (-900, 550, -900, 550) / SEARCH (-1050, 550, -1050, 550)
# ver10: 시험값을 되돌려 역회전 조향으로 복귀 (방향 전환 부스트 시험용)
# ver8: SEARCH (-500, 1000, 0, 900) -> (-300, 350, 0, 350)
#   라인을 놓쳤을 때 바깥 바퀴가 1000 으로 뛰어 급발진하던 문제
#   바깥은 직진과 같게, 안쪽 앞바퀴 역회전으로 앞으로 나가기보다 제자리에서 돌며 찾음
# ver8: SEARCH 뒤 안쪽 0 -> -300 (앞뒤 안쪽 모두 역회전 = 제자리 회전, 끌리는 바퀴 없음)
# ver6: SOFT 를 (300, 550, 300, 500) -> (175, 425, 200, 400)
#   좌우 차이(앞 250 / 뒤 200)는 그대로 두고 4바퀴 평균만 413 -> 300 으로 (직진과 같게)
#   꺾는 힘은 같고, 조향할 때 차가 빨라지지 않음

# 조향 중 뒷바퀴 최소 출력
REAR_MIN_SPEED = -1100
# ver8: 0 -> -500 (SEARCH 에서 뒤 안쪽도 역회전시켜 제자리 회전으로 라인을 찾기 위해)
# ver9: -500 -> -600 -> -1100 (HARD -900 / SEARCH -1050 이 잘리지 않게)
#   SOFT/HARD 는 뒤 안쪽이 양수라 영향 없음. 0 으로 되돌리면 뒤 안쪽 역회전 금지

DRIVE_COAST_VALUE = 1

FLIP_BOOST_SPEED = 1000
# ver10: 라인트레이싱 중 바퀴 회전 방향이 바뀌는 순간(SOFT <-> HARD 의 안쪽 바퀴 등) 새 방향으로 주는 출력
#   돌던 관성을 멈추고 반대로 돌리려면 큰 힘이 필요해서, 낮은 값으로는 어느 쪽으로도 못 돌고 멈춰버림
FLIP_BOOST_TIME = 0.06
# ver10: 방향 전환 부스트 시간 (초). 이 동안은 출력 변화 제한도 건너뜀
FLIP_MIN = 100
FLIP_COOLDOWN = 0.0
# ver12: 0.15 로 시험했더니 막힌 동안 바퀴가 반대 방향으로 계속 돌아 조향이 거꾸로 들어감 -> 0 (끔, ver11과 같음)
# ver12: 한 바퀴에 방향 전환 부스트가 걸린 뒤 이 시간(초) 안에는 다시 걸지 않음
#   센서가 경계(3 <-> 1)에서 루프마다 깜빡이면 +1000 / -1000 이 번갈아 걸려 바퀴가 떨기만 함
#   쿨다운 중 방향이 또 바뀌면 부스트 없이 출력 변화 제한(slew)으로 천천히 따라감
# ver10: 이 값보다 작은 출력(예: 힘 없이 굴러가는 1)은 '방향 없음'으로 보고 전환 부스트를 걸지 않음
# ver5: 라인트레이싱 중 바퀴 출력이 정확히 0 이 될 때 대신 보내는 값
#   motor.py 에서 0 = 브레이크(바퀴 잠금), 1 = 힘이 거의 없는 상태(브레이크 없이 굴러감)
#   조향 중 안쪽 바퀴가 잠겨 차가 덜컥거리던 문제 대응

# 앞-안쪽 바퀴 최소 출력
#   0  = 역회전 금지 (권장, 헛돌기 방지)
#   음수 = 역회전 허용 (바닥 마찰이 좋아 더 급하게 꺾어야 할 때만)
FRONT_INNER_MIN = -1100
# ver9: -500 -> -600 -> -1100 (HARD -900 / SEARCH -1050 이 잘리지 않게)

# 라인 놓침(IR=0) + 마지막 방향이 중앙일 때 직진 탐색 속도
SEARCH_FORWARD_SPEED = 350

# IR 값 -> (방향, 조향 단계)   방향: -1 왼쪽 / 1 오른쪽
STEER_TABLE = {
    4: (-1, LV_HARD),
    6: (-1, LV_SOFT),
    1: (1, LV_HARD),
    3: (1, LV_SOFT),
}

# ------------------------------------------
# 정체(헛돌기) 탈출 킥
# ------------------------------------------
# 엔코더가 없으므로 "같은 조향 센서값이 오래 안 바뀜" = 차가 멈춘 것으로 추정.
# 감지되면 짧게 4바퀴 모두 정회전으로 밀어 정지마찰을 끊고 다시 조향.
KICK_ENABLE = False
# ver9: 끔 (킥은 4바퀴 정회전이라 HARD/SEARCH 의 안쪽 역회전을 끊고 앞으로 밀었음.
#   SEARCH 중 센서가 계속 0 이면 0.5초마다 걸려 급발진처럼 보였음)
STALL_DETECT_TIME = 0.50    # 같은 값이 이 시간 이상 지속되면 정체로 판단
KICK_TIME = 0.10            # 킥 지속 시간
KICK_COOLDOWN = 0.40        # 킥 후 재감지 대기
#            앞in  앞out  뒤in  뒤out
KICK_PROFILE = (450, 850,   450,  850)

# 출력 상한 (세트장 크기 고려)
FOLLOW_MAX_SPEED = 1100
# ver9: 1000 -> 1100 (SEARCH 안쪽 -1050 이 상한에 잘리지 않게)

# 출력 변화량 제한 (주기당)
#   너무 크면 출력이 급변하면서 바퀴가 헛돌기 쉬움
#   '한 바퀴당' 값이라 SENSOR_INTERVAL 을 바꾸면 같은 비율로 같이 바꿀 것
FRONT_SLEW_STEP = 180
REAR_SLEW_STEP = 180
# ver2: 주기 0.02 -> 0.01 에 맞춰 400/300 에서 반으로 (초당 변화 속도는 같음)
# ver6: 주기 0.01 -> 0.004 에 맞춰 200/150 -> 80/60 (초당 변화 속도는 같음)
# ver9: 80/60 -> 180/180 (조향과 출발 부스트가 거의 바로 반영되게, 2000 은 제한 없음)
#   SOFT <-> HARD 는 한 번에, 출발 0 -> 800 은 0.02초에 걸쳐 바뀜
#   그래도 반응이 늦으면 올리고, 덜컥거리면 내리기

# 짧은 IR=0 공백에서는 이전 출력 유지
LINE_GAP_HOLD_TIME = 0.12

SENSOR_INTERVAL = 0.004
# 한 바퀴 끝나고 쉬는 시간. 실제 주기 = 이 값 + 처리 시간 (로그의 LOOP 로 확인)
# ver2: 0.02 -> 0.01 (교차로 7 을 놓치지 않도록 더 자주 확인)
# ver6: 0.01 -> 0.004 (작은 노드 대비). 로그 LOOP 평균이 4ms 근처인지 확인할 것
PRINT_INTERVAL = 0.10

REVERSE_SENSOR = True


# ==========================================
# 2. 교차로 설정
# ==========================================

JUNCTION_CONFIRM_TIME = 0.04
# 멈춘 상태에서 7 이 이 시간 동안 유지되면 교차로로 확정 (ver1 은 0.08)
JUNCTION_FALSE_TIME = 0.03
# ver3: 교차로 확인 중 7 이 아닌 값이 이 시간 동안 '계속' 나와야 교차로 아님으로 판단
#   이보다 짧은 깜빡임(노드 경계에서 센서가 잠깐 0 이 되는 것)은 무시
#   크게 잡으면 잡음을 많이 봐주지만 가짜 교차로에서 멈춰 있는 시간이 길어짐
JUNCTION_REARM_TIME = 0.30

JUNCTION_MIN_GAP_TIME = 0.8
# ver4: 교차로를 떠나 라인트레이싱을 시작한 뒤 이 시간이 지나야 다음 교차로 인식 가능
#   (JUNCTION_REARM_TIME 조건도 같이 만족해야 함)
#   노드 사이 가장 짧은 구간을 달리는 시간보다 짧게. 다음 노드를 놓치면 줄이기

JUNCTION_APPROACH_SPEED = 350
JUNCTION_APPROACH_TIME = 0.2
# ver12: 속도 400 -> 350, 시간 0.33 -> 0.2 (너무 많이 가서 줄임)
# 교차로 확인 후 차 중심을 노드 중심으로 옮기는 전진 (속도 / 시간)
# ver6: 직진 300 에 맞춰 450 / 0.08 -> 300 / 0.2 -> 0.3 -> 0.4 (12/4 테스트)
# ver7: 직진 350 으로 노드에 더 빨리 들어와 멈출 때 더 밀림 -> 0.4 -> 0.35 -> 0.27 (12/4 테스트)
# ver8: 마름모 노드를 없애서 0.27 -> 0.2
# ver9: 300 / 0.2 -> 400 / 0.3 (12/4. 300 은 멈춘 상태에서 출발을 못 해서 approach 시간이 안 먹었음)
#   조향까지 평균 300 으로 맞춘 뒤 노드에 천천히 들어와서 멈출 때 덜 밀림 -> 더 가야 중심
#   멈춘 상태에서 출발하므로 300 이 안 먹으면(바퀴가 안 돌면) 속도를 올리고 시간을 줄일 것

JUNCTION_TURN_SPEED = 1400
# 회전 LEAVE 단계(직진 팔 벗어나기) 출력. 출발 보정이 끝난 뒤 사용
# 양쪽 바퀴 크기가 같음 (역회전 -1400 / 정회전 +1400, ver1 은 1520)
# ver2: 전진 보정(+150)·역회전 보정(+200) 제거. 회전 중 앞으로 밀리던 문제 대응
#       역회전 바퀴는 보정 있을 때 잘 돌던 값(1100) 그대로, 정회전을 거기에 맞춤

TURN_SEEK_SPEED = 1200
# 회전 SEEK 단계(목표 팔 찾기) 출력 (역회전 -1200 / 정회전 +1200)
# 아직 다음 팔이 안 보일 때의 속도. 팔이 보이기 시작하면 아래 두 단계로 감속

TURN_SEEK_NEAR_SPEED = 1000
# 감속 1단계: 다음 팔이 회전 방향 쪽 끝 센서에만 보임 (좌회전 4 / 우회전 1, 목표까지 약 25도)
TURN_SEEK_FINAL_SPEED = 800
# 감속 2단계: 다음 팔이 끝 센서 + 가운데 센서에 걸침 (좌회전 6 / 우회전 3, 목표까지 약 15도)
# 관성을 줄여서 2(정중앙)에서 멈추게 함. 바퀴가 멈춰서 회전이 안 끝나면 올리기
# 한 번 감속하면 다시 빨라지지 않음 (4 -> 0 -> 6 처럼 센서 사이 틈이 있어도 유지)

TURN_SEEK_STALL_TIME = 0.30
# 감속 중 센서값이 이 시간 동안 안 바뀌면 바퀴가 멈춘 것으로 보고 짧게 부스트
TURN_SEEK_KICK_TIME = 0.05
# 감속 중 정체 시 부스트 시간 (출력은 SPIN_START_BOOST_SPEED)

SPIN_START_BOOST_SPEED = 1800
# 회전 LEAVE 를 시작할 때 처음 잠깐만 쓰는 출력 (역회전 -1800 / 정회전 +1800)
# ver6: 1900 -> 2300 -> 2000 (2300 은 회전이 너무 빨랐음)
# ver7: 2000 -> 1800 (회전 시작 순간 전류가 커서 파이 전압이 떨어져 ssh 가 끊기는 것으로 추정)
# 멈춘 바퀴를 출발시키는 힘(정지 마찰)이 돌고 있는 바퀴를 유지하는 힘보다 커서 필요
# 역회전 바퀴가 그래도 안 돌면 올리기 (car_movement_test 의 M 0.15 -1900 1900 으로 확인)
SPIN_START_BOOST_TIME = 0.1
# 회전 출발 보정 시간 (ver6: 0.15 -> 0.1, 빠르게 도는 구간을 짧게)

SPIN_REVERSE_EXTRA = 0
# 제자리 회전(교차로 회전 / 정렬) 때 역회전 바퀴에만 더 주는 출력 (0 이면 양쪽 같은 크기)
# 회전 중 앞으로 가면 올리고, 뒤로 밀리면 낮추기
# 12/4 테스트: 100 이면 뒤로 밀림 -> 0. 다시 앞으로 가면 그 사이 값(50)으로

FL_REVERSE_SCALE = 1.15
FL_REVERSE_EXTRA = 120
# 왼쪽 앞바퀴 역회전 개별 보정 (1번 권장안: 좌회전·좌측 급조향 시에만 적용하고 후진 주행에서는 제외)

RIGHT_TURN_REV_SCALE = 0.90
# 제자리 우회전 시 오른쪽 바퀴 역회전 비율 감속 (A안: 우회전 중 뒤로 밀림 방지)

ALIGN_START_BOOST_SPEED = 1500
# 정렬 회전 출발 보정 출력. 회전용(2000)보다 약하게 -> 라인을 덜 지나침
# 정렬은 방향을 바꿀 때마다 보정이 다시 걸려서, 세면 좌우로 흔들림(울라울라)
ALIGN_START_BOOST_TIME = 0.08
# 정렬 출발 보정 시간. 짧게 줘서 정지 마찰만 이기고 바로 내려옴

TURN_LEAVE_CONFIRM_TIME = 0.04
# 가운데 센서가 이 시간 동안 계속 꺼져 있어야 '직진 팔을 벗어났다'고 판단 (센서 잡음 방지)

TURN_MAX_TIME = 3.0
# 회전 시작부터 이 시간 안에 목표 팔을 못 찾으면 정지
# 정상 회전에 걸리는 시간을 재서 그 2~3배로 잡을 것

TURN_SETTLE_TIME = 0.10
# 회전 후 잠깐 정지 (관성 가라앉히기)

PRE_TURN_SETTLE_TIME = 0.2
# ver5: 회전 전 정렬이 끝나고 회전을 시작하기 전 잠깐 정지 (관성 가라앉히기)
# ver6: 0.1 -> 0.2. 회전 전 정렬을 꺼도(ALIGN_BEFORE_TURN = False) 항상 거침
#   정렬 중 돌던/전진하던 관성이 회전에 섞이지 않게 해서 매번 같은 조건에서 회전 시작


# ==========================================
# 3. 교차로 정렬 (J_ALIGN)
# ==========================================

ALIGN_SPIN_SPEED = 1000
# 정렬할 때 제자리 회전 출력 (출발 보정이 끝난 뒤)
# 1200 은 빨라서 라인을 지나치며 흔들림 -> 1000 으로 낮춤
# 정렬이 라인을 자주 지나치면(HUNTING) 낮추고, 안 돌면(STALL) 높이기

ALIGN_PULSE_ON = 0.0
# 0 이면 계속 회전 (기본)
# 낮은 출력에서 바퀴가 안 돌면 0.03 처럼 넣고 ALIGN_SPIN_SPEED 를 높여서 '세게 짧게 끊어서' 회전
ALIGN_PULSE_OFF = 0.04
# 펄스 모드에서 한 번 돌고 쉬는 시간

ALIGN_CREEP_SPEED = 400
# 센서가 아직 7(노드 위)이면 이 출력으로 앞으로 조금씩 전진
ALIGN_CREEP_MAX_TIME = 0.6
# 이 시간 넘게 전진해도 계속 7이면 정렬 없이 다음 동작으로

ALIGN_MAX_REVERSALS = 4
# 좌우 방향을 이만큼 바꿔도 2를 못 맞추면(헌팅) 지금 상태로 정렬 완료 처리
ALIGN_STALL_TIME = 0.8
# 정렬 중 센서값이 이 시간 동안 안 바뀌면(출력이 약해 차가 안 돎) 지금 상태로 정렬 완료 처리

ALIGN_BEFORE_STRAIGHT = False
# ver6: 교차로에서 직진(w) 전에 정렬할지. False 면 정렬 없이 바로 라인트레이싱 출발
#   정렬이 옆으로 비껴 선 것을 기울어진 것으로 착각해 차를 비트는 문제 때문에 기본으로 끔
ALIGN_BEFORE_TURN = False
# ver6: 교차로에서 회전(a/d) 전에 정렬할지. False 면 정렬 없이 회전 전 정지 후 바로 회전
#   12/4: 정렬이 비껴 선 것을 기울어진 것으로 착각해 차를 비트는 문제로 끔
ALIGN_AFTER_TURN = False
# 회전이 끝나고 새 팔을 잡으면 한 번 더 정렬한 뒤 라인트레이싱 시작
# 꺾인 각도로 들어가서 다음 노드까지 조향이 안 끝나는 문제 대응. False 면 바로 라인트레이싱
# ver8: True -> False (12/4, 정렬 3종 모두 끔. 라인트레이싱이 위치·방향 오차를 같이 바로잡게 함)


# ==========================================
# 3-0. 후진 통과 라인 확인
# ==========================================

EXIT_LINE_CONFIRM_TIME = 0.04
# x 로 교차로를 후진 통과할 때 뒤쪽 라인이 이 시간 동안 보이면 라인을 찾은 것으로 판단


# ==========================================
# 3-1. 후진 설정
# ==========================================

# 후진 직진 (IR=2) 출력 크기 (실제 출력은 음수)
#   후진은 센서가 꼬리 쪽이라 불안정 -> 전진보다 느리게
#   너무 낮아서 차가 안 움직이면 올릴 것
REVERSE_SPEED = 300
# ver11: 400 -> 300 (출발은 REVERSE_START_BOOST 가 맡으므로 낮춤)

REVERSE_START_BOOST_SPEED = 800
# ver11: 멈춘 상태에서 후진을 시작할 때 처음 잠깐만 쓰는 후진 출력 크기 (실제 출력은 음수)
# 후진 바퀴는 정지 마찰을 이기기 더 어려워서 400 으로는 출발을 못 할 수 있음
REVERSE_START_BOOST_TIME = 0.15
# ver11: 후진 출발 보정 시간 (초)

# 후진 조향 프로파일 (출력 크기, 실제 출력은 음수)
#   (앞-라인쪽, 앞-반대쪽, 뒤-라인쪽, 뒤-반대쪽)
#   라인쪽 = 센서에 라인이 보이는 쪽 (IR 4/6 -> 왼쪽, IR 1/3 -> 오른쪽)
#
#   후진 중 차 앞부분(센서)을 라인 쪽으로 돌리려면
#   '라인쪽' 바퀴를 더 빠르게 후진시켜야 함 (전진 조향과 세게 도는 쪽이 반대)
#     예) 라인이 왼쪽(IR=4): 왼쪽 -650 / 오른쪽 -150
#         -> 차가 반시계로 돌면서 앞부분이 왼쪽(라인 쪽)으로 이동
#   후진은 세게 꺾을수록 차 뒤쪽이 크게 휘므로 전진보다 약하게 시작
REVERSE_STEER_PROFILE = {
    #           앞line 앞opp  뒤line 뒤opp
    LV_SOFT:   (450,   300,   450,   200),   # IR 6 / 3
    LV_HARD:   (450,   -700,  450,   -700),  # IR 4 / 1
}
# ver12: (550, 100) 으로 시험했더니 조향이 너무 약해서 B안 (450, -700) 으로 되돌림 (떨림은 감수)
# ver11: 전진 조향(STEER_PROFILE)과 대칭이 되게 바꿈 (직진 300 기준으로 약하게)
#   후진 라인쪽 = 전진 바깥 역할, 후진 반대쪽 = 전진 안쪽 역할
#   HARD 반대쪽 -700 -> 실제 출력 +700 (반대쪽 바퀴는 앞으로 돎, 전진 HARD 안쪽 역회전과 같은 원리)
#   SOFT <-> HARD 로 반대쪽 바퀴 방향이 바뀔 때는 drive_wheels 의 방향 전환 부스트(FLIP_BOOST)가 그대로 걸림
#   이전 값: SOFT (500, 300, 500, 300) / HARD (650, 150, 650, 150)

# 후진 중 라인 놓침(IR=0)
#   이 시간까지는 직전 출력 유지, 넘으면 자동 정지 (후진은 탐색하지 않음)
REVERSE_LOST_STOP_TIME = 0.40
# ver12: 직선 후진으로 바꾸면서 쓰지 않음 (후진 중 0 이 나와도 멈추지 않음)
REVERSE_MAX_TIME = 4.0
# ver12: 후진 시작 후 이 시간(초) 안에 교차로(7)를 못 만나면 안전 정지
#   섹터 1칸을 후진 300 으로 가는 시간보다 넉넉하게. 긴 섹터에서 중간에 서면 늘리기

# 후진으로 교차로 감지 후 위치 맞춤
#   센서(차 앞쪽)가 교차로를 볼 때 차 중심은 이미 교차로를 지나 있음
#   -> 정지 후 '전진'으로 이만큼 되돌아와서, 전진으로 도착했을 때와 같은 위치에 멈춤
#   후진 관성으로 더 밀려나 회전 후 라인이 어긋나면 조금 늘릴 것
#   0 으로 두면 센서가 교차로를 본 자리에서 바로 멈춤
REVERSE_JUNCTION_APPROACH_TIME = 0.2
# ver12: 0.35 -> 0.4 -> 0.45 -> 0.5 -> 0.4 -> 0.3 -> 0.2 (출발 부스트를 넣어서 다시 줄임)
REVERSE_APPROACH_BOOST_SPEED = 800
REVERSE_APPROACH_BOOST_TIME = 0.1
# ver12: 후진으로 도착한 뒤 위치 맞춤(앞으로)을 시작할 때 처음 이 시간(초) 동안 이 출력으로
#   역회전으로 도착해 멈춘 바퀴를 정회전으로 출발시키려면 더 큰 힘이 필요함. 그 뒤는 JUNCTION_APPROACH_SPEED
#   부스트만큼 더 가므로 REVERSE_JUNCTION_APPROACH_TIME 을 다시 줄여서 맞춰야 함

# 교차로 대기에서 x (후진 직진 통과)
#   센서가 차 앞쪽이라 교차로 가로선을 센서가 지나가야 뒤쪽 라인을 볼 수 있음
#   가로선(7)을 지나기 전이면서 이 시간 전에 보이는 라인은 앞쪽 라인이므로 무시
REVERSE_EXIT_MIN_TIME = 0.45
# 이 시간 안에 뒤쪽 라인을 못 찾으면 정지
REVERSE_EXIT_MAX_TIME = 1.50


# ==========================================
# 3-2. 관제 통신 설정 (MQTT 규약 v0.7)
# ==========================================
#
#  관제 -> 차   agv/control/cmd  (QoS 1)
#    {"cmd_type": "PATH", "plan_id": 1764700001, "base_node_seq": 0, "start_cmd": "S",
#     "nodes": ["N2", "N6", "N7", "N8", "N12"], "commands": ["R", "L", "S", "R", "P"], "timestamp": ...}
#    {"cmd_type": "STOP"}
#  차 -> 관제   agv/car/status   (QoS 1) 0.5초마다 + 내용이 바뀌는 즉시
#    {"state": "MOVING", "passed_node": "N2", "node_seq": 1, "plan_id": ..., "last_reject": null, "timestamp": ...}
#
#  역할 분담
#    수신·검증·중복 거르기·대기칸·리스트 보관 -> control_mqtt.cmd_receiver
#    상태 보고                                 -> control_mqtt.status_reporter
#    수락·거부, start_cmd(R1~R4), 교차로 행동  -> route_exec (J_ALIGN·J_PRE_TURN·J_TURN·J_SETTLE·R_EXIT 중 받은 행동은 끝난 뒤 실행)
#    이 파일: route_exec.tick(car) (메인 루프 매 주기)
#             route_exec.on_junction_confirmed(car) (교차로 확인 순간, J_VERIFY 끝: 행동 꺼냄 + node_seq 보고)
#             route_exec.on_junction(car) (교차로 중심에 멈춘 순간, J_HOLD 진입: 꺼내 둔 행동 실행)
#  교차로 행동(run_junction_command)은 키보드 J_HOLD 의 w/x/a/d 와 똑같이 동작
#    S = w (직진: 정렬 옵션 -> 라인트레이싱) / L·R = a·d (정렬 옵션 -> 회전 전 정지 -> 센서 회전)
#    B = x (이 교차로를 빠져나가 이전 노드까지 직선 후진)
#  통신이 끊겨도 차는 세우지 않고 받은 리스트대로 계속 주행 (control_mqtt 가 자동 재접속)

NET_ENABLE = True
# False 로 두면 통신 없이 키보드만으로 주행 테스트 (명령행 --no-net 과 같음)

MQTT_BROKER_IP = cmd_receiver.BROKER_HOST
# 브로커(Mosquitto)가 돌고 있는 관제 Pi 주소 (control_mqtt 설정을 그대로 사용)

MQTT_PORT = cmd_receiver.BROKER_PORT

CMD_STRAIGHT = "S"
CMD_LEFT = "L"
CMD_RIGHT = "R"
CMD_STOP = "P"
CMD_BACK = "B"


# ==========================================
# 3-3. 전방 비상정지 설정 (live_cam.py 전방 감시 프로세스 연동)
# ==========================================
#
#  전방 카메라 사다리꼴에 대상(human / box / forklift)이 디바운싱 후 잡히거나,
#  live_cam.py 의 감시 결과가 SAFETY_STALE_TIMEOUT(1초) 넘게 끊기면
#  should_stop_motor = True. 이때 아래 '전진' 동작 중이면 모터만 즉시 정지한다.
#    - 상태 이름·경로 리스트·진행 위치는 그대로 유지, 관제 보고는 STOP
#    - 멈춘 동안 그 동작의 시간 타이머도 멈추고, 풀리면 출발 보정과 함께 남은 시간만큼 이어서 진행
#  정렬·회전(J_ALIGN / J_PRE_TURN / J_TURN / J_SETTLE, 제자리 동작), 후진(R_*), 교차로 대기(J_HOLD),
#  정지(STOP)에는 적용하지 않는다.
#  후진으로 도착한 교차로의 위치 맞춤 전진(J_VERIFY / J_APPROACH, junction_reverse)도 제외
#    (짧은 되돌림 동작이라 여기서 막히면 교차로 도착 처리가 안 되어 교착됨)

SAFETY_ENABLE = True
# False 로 두면 전방 비상정지 없이 주행 (명령행 --no-safety 와 같음)

ESTOP_STATES = (ST_DRIVE, ST_STEER, ST_J_VERIFY, ST_J_APPROACH)

ESTOP_SKIP_ENTRY_ACTIONS = ("L", "R", "B")
# 교차로 진입(J_VERIFY/J_APPROACH) 중 다음 행동이 이것이면 비상정지 생략 (정면 섹터로 들어가지 않음)

ESTOP_TIMER_FIELDS = (
    "approach_started", "junction_since", "junction_off_since", "line_lost_since",
    "rearm_since", "junction_left_at", "stall_since", "kick_until", "kick_cooldown_until",
)
# 비상정지가 풀릴 때 멈춘 시간만큼 뒤로 미룰 시각 값들 (모두 time.monotonic 기준)
# follow_started(출발 보정 기준)는 미루지 않고 재출발 시각으로 새로 잡아 출발 보정을 다시 건다


# ==========================================
# 4. 보조 함수
# ==========================================

def correct_ir(value):

    if not REVERSE_SENSOR:
        return value

    return (
        ((value & 1) << 2)
        | (value & 2)
        | ((value & 4) >> 2)
    )


def classify_ir(value):
    """센서값을 세 가지 상황으로 분류"""

    if value == 2:
        return EV_DRIVE

    if value == 7:
        return EV_JUNCTION

    return EV_STEER


def clamp(value, low, high):
    return max(low, min(high, value))


def limit(value):
    return clamp(value, -FOLLOW_MAX_SPEED, FOLLOW_MAX_SPEED)


def step_towards(current, target, step):

    if current < target:
        return min(current + step, target)

    if current > target:
        return max(current - step, target)

    return current


def direction_from_ir(value):

    if value in (4, 6):
        return -1

    if value in (1, 3):
        return 1

    if value == 2:
        return 0

    return None


# ==========================================
# 5. 차량 클래스
# ==========================================

class Car:

    def __init__(self):

        self.motor = Ordinary_Car()
        self.infrared = Infrared()

        self.state = ST_STOP
        self.action = "INITIAL_STOP"

        self.raw = 0
        self.ir = 0

        # (앞왼, 앞오, 뒤왼, 뒤오)
        self.last_motor = None

        # 현재 조향 정보
        #   line_dir: -1 왼쪽 / 0 중앙 / 1 오른쪽
        self.line_dir = 0
        self.steer_level = LV_NONE

        self.line_lost_since = None

        # 정체(헛돌기) 감지 / 킥
        self.stall_value = None
        self.stall_since = 0.0
        self.kick_until = None
        self.kick_cooldown_until = 0.0

        # 교차로
        self.junction_armed = True
        self.junction_since = None
        self.junction_off_since = None
        # 교차로 확인 중 7 이 아닌 값이 처음 나온 시각 (ver3)
        self.rearm_since = None
        self.junction_left_at = -1e9
        # 교차로를 떠나 라인트레이싱(전진/후진)을 시작한 시각 (ver4)

        self.approach_started = 0.0
        self.approach_duration = 0.0

        # 후진
        self.junction_reverse = False   # 후진 중에 교차로를 만났는지
        self.r_exit_crossed = False     # 후진 통과 중 센서가 교차로 가로선을 지났는지

        # 교차로 정렬
        self.junction_cmd = None
        # 정렬 후 실행할 동작 (STRAIGHT / LEFT / RIGHT)
        self.align_started = 0.0
        self.align_dir = 0
        self.align_reversals = 0
        self.align_value = None
        self.align_value_since = 0.0
        self.align_spin_since = 0.0
        # 정렬 회전을 시작한(또는 방향을 바꾼) 시각. 출발 보정에 사용
        self.align_hint = 0
        # 라인이 안 보일 때(0) 돌아볼 방향. 회전 후 정렬에서만 사용 (-1 왼쪽 / 1 오른쪽)

        # 회전
        self.turn_started = 0.0
        self.turn_dir = 0
        self.turn_phase = None
        self.turn_off_since = None
        self.turn_seen_arm = False
        self.turn_seek_level = "FAST"
        self.turn_seek_value = None
        self.turn_seek_value_since = 0.0
        self.turn_kick_until = 0.0
        self.settle_started = 0.0
        self.pre_turn_started = 0.0
        # 회전 전 정지를 시작한 시각 (ver5)

        # 후진 통과
        self.exit_started = 0.0
        self.exit_line_since = None

        self.last_print = 0.0

        self.follow_started = 0.0
        self.reverse_started = -1e9
        self.reverse_drive_since = -1e9
        # ver11: 후진 출발 보정 시작 시각 (멈춘 상태에서 후진을 시작할 때만 바뀜)

        self.flip_until = [0.0, 0.0, 0.0, 0.0]
        self.flip_last = [-1.0, -1.0, -1.0, -1.0]
        # ver12: 바퀴별 마지막 방향 전환 부스트 시작 시각 (쿨다운용)
        self.flip_dir = [0, 0, 0, 0]
        # 바퀴별 방향 전환 부스트 끝나는 시각 / 부스트 방향 (앞왼, 앞오, 뒤왼, 뒤오) (ver10)
        # 라인트레이싱을 시작한 시각. 직진 출발 보정에 사용

        self.loop_prev = None
        self.loop_sum = 0.0
        self.loop_count = 0
        self.loop_max = 0.0
        # 실제 반복 주기 측정용 (직전 바퀴 시작 시각 / 합계 / 횟수 / 최대)

        # 관제 경로 (리스트·진행 위치·node_seq 는 control_mqtt, 판단은 route_exec 가 보관)
        self.stopped_at_junction = False
        # 마지막 정지가 교차로 위였는지 (route_exec 가 L/R 허용 판단에 사용)

        # 전방 비상정지
        self.safety = None
        # safety_link.RemoteSafety (main 에서 연결, None 이면 비상정지 없음)

        self.estop_active = False
        # 비상정지로 모터를 세운 상태인지 (route_exec 가 보고 상태·판단에 사용)

        self.estop_since = None
        # 비상정지 시작 시각 (풀릴 때 타이머를 이만큼 뒤로 미룸)

        self.drive_mode = None
        # 전방 감시에 마지막으로 알린 구동 방향 ("F" / "B")

        self.stop_motor()

    # ======================================
    # 6. 상태 전이
    # ======================================

    def set_state(self, new_state):

        if new_state == self.state:
            return

        print(
            f"\n[STATE] {self.state} -> {new_state}",
            flush=True
        )

        self.state = new_state

        self.notify_drive_mode()
        # 후진 상태로 바뀌면 전방 정지 우회, 전진 상태로 돌아오면 전방 감시 재개

    # ======================================
    # 7. 모터 출력
    # ======================================
    #
    # Freenove Ordinary_Car.set_motor_model(d1, d2, d3, d4)
    #   d1 = 왼쪽 앞, d2 = 왼쪽 뒤, d3 = 오른쪽 앞, d4 = 오른쪽 뒤

    def move(self, front_left, front_right, rear_left, rear_right):

        if (
            front_left < 0
            and front_right > 0
            and self.state not in (ST_R_DRIVE, ST_R_STEER, ST_R_EXIT)
        ):
            front_left = front_left * FL_REVERSE_SCALE - FL_REVERSE_EXTRA
            # 좌회전·좌측 급조향(왼쪽 앞 역회전 + 오른쪽 앞 정회전)일 때만 보정하고, 후진(R_*)에는 적용하지 않음

        command = (
            int(round(front_left)),
            int(round(front_right)),
            int(round(rear_left)),
            int(round(rear_right)),
        )

        if command == self.last_motor:
            return

        fl, fr, rl, rr = command

        self.motor.set_motor_model(fl, rl, fr, rr)

        self.last_motor = command

    def move_sides(self, left, right):
        """좌/우 측면 단위 출력 (교차로 회전, 탈출용)"""

        self.move(left, right, left, right)

    def stop_motor(self):

        self.move(0, 0, 0, 0)

    def drive_wheels(
        self,
        front_left,
        front_right,
        rear_left,
        rear_right,
        rear_floor=0
    ):
        """
        라인트레이싱용 출력 (4바퀴 개별).
        앞/뒤 각각 다른 변화량 제한 적용.
        rear_floor > 0 이면 변화량 제한 중에도 뒷바퀴가 그 값 아래로 내려가지 않음.
        """

        target = (
            limit(front_left),
            limit(front_right),
            limit(rear_left),
            limit(rear_right),
        )

        old = self.last_motor or (0, 0, 0, 0)

        steps = (
            FRONT_SLEW_STEP,
            FRONT_SLEW_STEP,
            REAR_SLEW_STEP,
            REAR_SLEW_STEP,
        )

        now = time.monotonic()
        out = []

        for i, (o, t, s) in enumerate(zip(old, target, steps)):

            t_dir = (t > FLIP_MIN) - (t < -FLIP_MIN)
            o_dir = (o > FLIP_MIN) - (o < -FLIP_MIN)
            # 목표 / 지금 출력의 방향 (1 정회전, -1 역회전, 0 거의 멈춤)

            if (t_dir and o_dir and t_dir != o_dir
                    and now - self.flip_last[i] >= FLIP_COOLDOWN):
                self.flip_until[i] = now + FLIP_BOOST_TIME
                self.flip_dir[i] = t_dir
                self.flip_last[i] = now
                # ver12: 쿨다운(FLIP_COOLDOWN) 안이면 부스트 없이 slew 로만 따라감
                # ver10: 회전 방향이 바뀜 -> 새 방향으로 잠깐 세게

            if now < self.flip_until[i] and t_dir == self.flip_dir[i]:
                out.append(t_dir * max(abs(t), FLIP_BOOST_SPEED))
                # 방향 전환 부스트 중 (출력 변화 제한 건너뜀)
            else:
                out.append(step_towards(o, t, s))

        fl, fr, rl, rr = out

        if rear_floor > 0:
            rl = max(rl, rear_floor)
            rr = max(rr, rear_floor)

        fl, fr, rl, rr = (
            DRIVE_COAST_VALUE if v == 0 else v
            for v in (fl, fr, rl, rr)
        )
        # ver5: 주행 중에는 바퀴에 정확히 0 을 보내지 않음
        #   motor.py 는 0 을 '브레이크(바퀴 잠금)'로 처리해서, 조향 중 안쪽 바퀴가 0 이면
        #   잠긴 바퀴가 바닥에 끌려 차가 덜컥거림 -> 1 로 바꿔서 힘 없이 굴러가게(브레이크 없음)
        #   (HARD/SEARCH 의 뒤 안쪽 0, 출력이 바뀌며 0 을 지나는 순간 모두 해당)
        #   정지(stop_motor)는 이 함수를 거치지 않으므로 그대로 브레이크로 섬

        self.move(fl, fr, rl, rr)

    @staticmethod
    def map_sides(direction, profile):
        """
        (앞in, 앞out, 뒤in, 뒤out) -> (앞왼, 앞오, 뒤왼, 뒤오)
        direction < 0 : 좌회전 (안쪽 = 왼쪽)
        direction > 0 : 우회전 (안쪽 = 오른쪽)
        """

        f_in, f_out, r_in, r_out = profile

        if direction < 0:
            return f_in, f_out, r_in, r_out

        return f_out, f_in, r_out, r_in

    def apply_steer(self, direction, level):
        """방향 / 조향 단계 -> 실제 바퀴 출력"""

        boost = 0
        if time.monotonic() - self.follow_started < START_BOOST_TIME:
            boost = START_BOOST_SPEED - FORWARD_SPEED
        # ver7: 출발 직후(START_BOOST_TIME) 센서가 2 가 아니어도 출발 보정
        #   양쪽 바퀴에 같은 값을 더해서 좌우 차이(조향 방향)는 그대로, 평균만 올려 정지 마찰을 이김
        #   follow_started 는 멈춘 상태에서 라인트레이싱을 시작할 때만 바뀌므로 주행 중에는 안 걸림

        # 중앙 (조향 없음)
        if direction == 0 or level == LV_NONE:

            if level == LV_SEARCH:
                speed = SEARCH_FORWARD_SPEED
            else:
                speed = FORWARD_SPEED

            speed += boost

            self.drive_wheels(
                speed, speed, speed, speed,
                rear_floor=REAR_MIN_SPEED
            )
            return

        f_in, f_out, r_in, r_out = STEER_PROFILE[level]

        # 안전 하한 적용
        f_in = max(f_in, FRONT_INNER_MIN)
        r_in = max(r_in, REAR_MIN_SPEED)
        r_out = max(r_out, REAR_MIN_SPEED)

        fl, fr, rl, rr = self.map_sides(
            direction,
            (f_in + boost, f_out + boost, r_in + boost, r_out + boost)
        )

        self.drive_wheels(
            fl, fr, rl, rr,
            rear_floor=REAR_MIN_SPEED
        )

    # --------------------------------------
    # 정체(헛돌기) 탈출 킥
    # --------------------------------------

    def reset_stall(self):

        self.stall_value = None
        self.kick_until = None

    def run_kick(self, value, now):
        """
        True 반환 시 이번 주기는 킥 출력으로 처리됨.
        같은 조향 센서값이 STALL_DETECT_TIME 이상 지속되면
        차가 헛돌며 멈춘 것으로 보고 짧게 밀어준다.
        """

        if not KICK_ENABLE:
            return False

        # 킥 진행 중
        if self.kick_until is not None:

            if now < self.kick_until:
                return True

            # 킥 종료
            self.kick_until = None
            self.kick_cooldown_until = now + KICK_COOLDOWN
            self.stall_since = now
            return False

        # 센서값이 바뀌었으면 차가 움직이고 있다고 판단
        if value != self.stall_value:

            self.stall_value = value
            self.stall_since = now
            return False

        if now < self.kick_cooldown_until:
            return False

        if now - self.stall_since < STALL_DETECT_TIME:
            return False

        # 킥 시작 (변화량 제한 없이 즉시 출력)
        if self.line_dir == 0:

            speed = KICK_PROFILE[1]
            self.move(speed, speed, speed, speed)
            self.action = "KICK_FORWARD"

        else:

            self.move(*self.map_sides(self.line_dir, KICK_PROFILE))
            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"KICK_{side}"

        self.kick_until = now + KICK_TIME

        print(f"\n[STALL -> {self.action}]", flush=True)

        return True

    # ======================================
    # 8. 전체 정지
    # ======================================

    def stop_all(self, reason="MANUAL_STOP"):

        self.stop_motor()

        if self.state != ST_STOP:
            self.stopped_at_junction = self.state == ST_J_HOLD
        # 교차로 대기 중에 멈췄는지 기록 (route_exec 가 다음 명령 L/R 허용 판단에 사용).
        # 이미 STOP 인데 또 불린 경우는 기존 값 유지

        self.set_state(ST_STOP)
        self.action = reason

        self.line_lost_since = None
        self.junction_since = None
        self.rearm_since = None

        self.exit_line_since = None

        self.junction_reverse = False
        self.r_exit_crossed = False

        print(
            "\n[STOP]",
            reason,
            flush=True
        )

    # ======================================
    # 9. 라인트레이싱 시작
    # ======================================

    def start_follow(self, keep_direction=False):

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        if not keep_direction:
            self.line_dir = 0
            self.steer_level = LV_NONE

        self.follow_started = time.monotonic()
        # 라인트레이싱은 항상 멈춘 상태에서 시작함 (w 출발 / 정렬 후 / 교차로 오인식 후)
        # -> 이 시각부터 START_BOOST_TIME 동안 직진은 출발 보정 출력으로

        if not self.junction_armed:
            self.junction_left_at = self.follow_started
            # 교차로를 처리하고 떠나는 중 -> 다음 교차로 인식까지 최소 시간 재기 시작

        self.action = "FOLLOW_START"
        self.set_state(ST_DRIVE)

    # ======================================
    # 10. 교차로 재인식
    # ======================================

    def update_rearm(self, value, now):

        if self.junction_armed:
            return

        if value == 7:

            self.rearm_since = None
            return
            # 아직 노드 위 -> 처음부터 다시 잼

        if self.rearm_since is None:

            if value in (1, 2, 3, 4, 5, 6):
                self.rearm_since = now
                # 노드를 벗어나 라인을 처음 본 시각부터 잼
            return

        if now - self.junction_left_at < JUNCTION_MIN_GAP_TIME:
            return
            # ver4: 교차로를 떠난 지 얼마 안 됨 -> 방금 그 노드로 되돌아온 것일 수 있어서 아직 인식 안 함

        if now - self.rearm_since >= JUNCTION_REARM_TIME:

            self.junction_armed = True
            self.rearm_since = None

            print("\n[JUNCTION READY]")

        # ver2: 라인을 잠깐 놓친 0 으로는 리셋하지 않음
        #   (예전에는 0 이 나올 때마다 처음부터 다시 재서, 지그재그 중 0 이 끼면
        #    다음 노드까지 잠금이 안 풀려 노드를 그냥 지나쳤음)

    # ======================================
    # 11. 라인트레이싱 상태 머신 (DRIVE / STEER)
    # ======================================

    def follow_step(self, value, now):

        self.update_rearm(value, now)

        event = classify_ir(value)

        # ---------- IR == 7 : 교차로 ----------
        if event == EV_JUNCTION:

            if self.junction_armed:
                self.enter_junction(now)
                return

            # 방금 처리한 교차로 위 -> 직진 통과
            if not self.action.startswith("PASS_JUNCTION"):
                # 출발 부스트 중에는 PASS_JUNCTION_BOOST 라서 startswith 로 비교 (한 번만 출력)
                print("\n[JUNCTION SKIPPED] 교차로 인식 잠금 중 -> 직진 통과", flush=True)
                # 방금 처리한 노드 위라면 정상. 다음 노드에서 이게 찍히면 잠금이 늦게 풀린 것

            self.set_state(ST_DRIVE)
            self.drive_step("PASS_JUNCTION")
            return

        # ---------- IR == 2 : 정상 직진 ----------
        if event == EV_DRIVE:

            self.set_state(ST_DRIVE)
            self.drive_step("FORWARD")
            return

        # ---------- 그 외 : 조향 ----------
        self.set_state(ST_STEER)
        self.steer_step(value, now)

    # --------------------------------------
    # DRIVE
    # --------------------------------------

    def drive_step(self, action):

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        self.line_dir = 0
        self.steer_level = LV_NONE

        self.reset_stall()

        self.action = action

        speed = FORWARD_SPEED

        if time.monotonic() - self.follow_started < START_BOOST_TIME:
            speed = START_BOOST_SPEED
            self.action = action + "_BOOST"
            # 출발 직후 -> 정지 마찰을 이기도록 잠깐 세게

        self.drive_wheels(speed, speed, speed, speed)

    # --------------------------------------
    # STEER (뒷바퀴 최소 출력 유지 + 앞바퀴/바깥쪽 뒷바퀴 조향)
    # --------------------------------------

    def steer_step(self, value, now):

        # 정체 감지 시 짧게 밀어주기
        if self.run_kick(value, now):
            return

        # IR=0 : 라인 놓침
        if value == 0:
            self.handle_line_lost(now)
            return

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        if value in STEER_TABLE:

            self.line_dir, self.steer_level = (
                STEER_TABLE[value]
            )

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "KEEP_PREVIOUS"

        self.apply_steer(self.line_dir, self.steer_level)

    def handle_line_lost(self, now):

        if self.line_lost_since is None:

            self.line_lost_since = now
            print("\n[LINE LOST]")

        elapsed = now - self.line_lost_since

        # 1단계: 짧은 공백 -> 이전 조향 그대로
        if elapsed < LINE_GAP_HOLD_TIME:

            self.action = "GAP_HOLD"
            self.apply_steer(self.line_dir, self.steer_level)
            return

        # 2단계: 마지막 방향으로 계속 탐색 (자동 정지 없음)
        if self.line_dir < 0:
            self.action = "SEARCH_LEFT"
        elif self.line_dir > 0:
            self.action = "SEARCH_RIGHT"
        else:
            self.action = "SEARCH_FORWARD"

        self.steer_level = LV_SEARCH
        self.apply_steer(self.line_dir, LV_SEARCH)

    # ======================================
    # 12. 교차로 진입 / 확인
    # ======================================

    def enter_junction(self, now, reverse=False):

        self.stop_motor()

        self.line_lost_since = None
        self.junction_since = now
        self.junction_off_since = None

        # 후진 중에 만난 교차로인지 기억 (위치 맞춤 / 오인식 복귀 방향에 사용)
        self.junction_reverse = reverse

        self.action = "VERIFY_JUNCTION"
        self.set_state(ST_J_VERIFY)

        if reverse:
            print("\n[JUNCTION CHECK] (REVERSE)")
        else:
            print("\n[JUNCTION CHECK]")

    def verify_junction(self, value, now):

        self.stop_motor()

        if value == 7:

            if self.junction_off_since is not None:
                print(
                    f"\n[JUNCTION FLICKER IGNORED]"
                    f" {now - self.junction_off_since:.2f}s",
                    flush=True
                )
                # 7 이 아닌 값이 잠깐 나왔다가 다시 7 -> 깜빡임으로 보고 무시

            self.junction_off_since = None

            if (
                now - self.junction_since
                >= JUNCTION_CONFIRM_TIME
            ):

                self.junction_armed = False
                self.rearm_since = None
                self.junction_since = None

                print("\n[JUNCTION CONFIRMED]")

                # [훅 2] 교차로 확인 -> 이 교차로의 행동을 꺼내 둠, node_seq +1 이 이 순간 관제로 보고됨 (route_exec)
                # 행동 실행은 중심에 멈춘 뒤 [훅 1] 에서. 이후 받은 계획은 다음 교차로부터 적용
                route_exec.on_junction_confirmed(self)

                self.start_approach()

            return

        # 7 이 아님 -> 바로 판단하지 않고 계속되는지 지켜봄
        if self.junction_off_since is None:
            self.junction_off_since = now
            return

        if now - self.junction_off_since < JUNCTION_FALSE_TIME:
            return
            # 아직 잠깐일 수 있음 (깜빡임)

        # 7 이 아닌 값이 JUNCTION_FALSE_TIME 동안 계속됨 -> 교차로 오인식 -> 라인트레이싱 복귀
        self.junction_since = None
        self.junction_off_since = None

        print("\n[FALSE JUNCTION]")

        # 원래 가던 방향으로 복귀
        if self.junction_reverse:
            self.start_reverse(arm_next_junction=False)
            self.reverse_step(value, now)
        else:
            self.start_follow()
            self.follow_step(value, now)

    # ======================================
    # 13. 교차로 진입 전진 (위치 맞춤)
    # ======================================
    #
    #  전진 도착: 센서가 교차로를 본 시점에 차 중심은 아직 교차로 앞
    #             -> 전진해서 차 중심을 교차로 위로
    #  후진 도착: 센서가 교차로를 본 시점에 차 중심은 이미 교차로를 지남
    #             -> 역시 '전진'해서 차 중심을 교차로 위로 되돌림
    #  두 경우 모두 센서가 교차로를 보는 차 위치는 같으므로 전진 거리도 같음

    def start_approach(self):

        self.set_state(ST_J_APPROACH)

        self.approach_started = time.monotonic()

        if self.junction_reverse:
            self.approach_duration = REVERSE_JUNCTION_APPROACH_TIME
            self.action = "R_JUNCTION_APPROACH"
        else:
            self.approach_duration = JUNCTION_APPROACH_TIME
            self.action = "JUNCTION_APPROACH"

        if self.approach_duration <= 0:
            return

        speed = REVERSE_APPROACH_BOOST_SPEED if self.junction_reverse else JUNCTION_APPROACH_SPEED
        # ver12: 후진 도착이면 출발 부스트로 시작 (approach_step 에서 시간이 지나면 낮춤)
        self.move_sides(speed, speed)

    def approach_step(self, now):

        elapsed = now - self.approach_started

        if elapsed < self.approach_duration:

            if self.junction_reverse and elapsed >= REVERSE_APPROACH_BOOST_TIME:
                self.move_sides(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED)
            # ver12: 후진 도착 부스트 시간이 지나면 평소 위치 맞춤 출력으로

            return

        self.stop_motor()

        self.action = "JUNCTION_STOP"
        self.set_state(ST_J_HOLD)

        # [훅 1] 교차로 중심에 멈춤 -> [훅 2] 에서 꺼내 둔 이 교차로의 행동을 실행 (route_exec)
        if route_exec.on_junction(self) is None:
            print("\n[JUNCTION] w=직진 x=후진 a=좌회전 d=우회전", flush=True)
            # 리스트가 비어 할 일 없음 -> 교차로 대기 (상태 보고 STOP). 키보드로 진행 가능

    # ======================================
    # 14. 교차로 정렬 (J_ALIGN)
    # ======================================
    #
    #  교차로 중심에 멈추면 센서(차 앞쪽)는 직진 팔 위에 있다.
    #  이때 센서값으로 차가 기울어진 방향을 알 수 있으므로,
    #  가운데 센서(2)에 라인이 오도록 제자리에서 살짝 돌려 방향을 맞춘다.

    def spin(self, direction, speed):
        """
        제자리 회전. direction -1 = 왼쪽(반시계), 1 = 오른쪽(시계)
        정회전 바퀴 = speed, 역회전 바퀴 = speed + SPIN_REVERSE_EXTRA (앞으로 밀리지 않게)
        """

        reverse = speed + SPIN_REVERSE_EXTRA
        # 역회전 바퀴 크기

        if direction < 0:
            self.move_sides(-reverse, speed)
            # 왼쪽 회전: 왼쪽 바퀴 역회전, 오른쪽 바퀴 정회전
        else:
            self.move_sides(speed, -int(reverse * RIGHT_TURN_REV_SCALE))
            # 오른쪽 회전(A안): 왼쪽 바퀴 정회전, 오른쪽 바퀴 역회전 비율 감속 (뒤로 밀림 방지)

    def start_align(self, cmd, hint=0):
        """
        J_HOLD 에서 w/a/d 를 누르면 호출. cmd = STRAIGHT / LEFT / RIGHT
        회전이 끝난 뒤에도 호출. cmd = AFTER_TURN, hint = 라인이 있을 법한 방향
        """

        now = time.monotonic()

        self.junction_cmd = cmd
        # 정렬이 끝나면 실행할 동작

        self.align_hint = hint
        # 처음부터 라인이 안 보이면 이 방향으로 돌아서 찾음 (0 이면 찾지 않음)

        self.align_started = now
        self.align_dir = 0
        self.align_reversals = 0
        self.align_value = None
        self.align_value_since = now

        self.junction_armed = False
        self.rearm_since = None
        # 정렬·회전 뒤 같은 교차로를 다시 인식하지 않도록 잠금

        self.action = "ALIGN_" + cmd
        self.set_state(ST_J_ALIGN)

    def align_step(self, value, now):

        elapsed = now - self.align_started

        # 1) 아직 노드 위(7) -> 조금 더 전진 (approach 가 짧았던 경우)
        #    ver4: 회전 후 정렬(AFTER_TURN)에서는 전진하지 않음
        #    회전 후의 7 은 센서가 노드를 스치는 것이라, 전진하면 비스듬한 방향으로 밀려 위치가 틀어짐
        #    -> 아래 4) 에서 '판단 불가'로 보고 하던 방향(또는 힌트 방향)으로 계속 회전
        if value == 7 and self.junction_cmd != "AFTER_TURN":

            if elapsed < ALIGN_CREEP_MAX_TIME:
                self.action = "ALIGN_CREEP"
                self.move_sides(ALIGN_CREEP_SPEED, ALIGN_CREEP_SPEED)
                return

            self.finish_align("CREEP_TIMEOUT")
            return

        # 2) 가운데 센서만 라인 -> 정렬 완료
        if value == 2:
            self.finish_align("OK")
            return

        # 3) 센서값이 오래 안 바뀜 -> 출력이 약해 안 도는 것으로 보고 정렬 완료 처리
        if value != self.align_value:
            self.align_value = value
            self.align_value_since = now

        elif now - self.align_value_since >= ALIGN_STALL_TIME:
            self.finish_align("STALL")
            return

        # 4) 돌 방향 결정 (라인이 보이는 쪽으로)
        direction = direction_from_ir(value)
        # 4/6 -> -1(왼쪽), 1/3 -> 1(오른쪽), 0/5 -> None(판단 불가)

        if direction is None:
            direction = self.align_dir or self.align_hint
            # 판단 불가면 하던 방향 유지. 아직 돈 적이 없으면 힌트 방향으로

        if direction == 0:
            self.finish_align("NO_LINE")
            return
            # 처음부터 라인이 안 보이면 돌 방향을 알 수 없음

        if direction != self.align_dir:

            self.align_spin_since = now
            # 처음 돌기 시작하거나 방향이 바뀜 = 바퀴가 멈췄다 다시 출발 -> 출발 보정 시작

            if self.align_dir != 0:

                self.align_reversals += 1
                # 방향이 바뀜 = 라인을 지나쳐서 되돌아가는 중

                if self.align_reversals > ALIGN_MAX_REVERSALS:
                    self.finish_align("HUNTING")
                    return

        self.align_dir = direction

        # 5) 회전 (펄스 모드면 켜고 끄기 반복)
        period = ALIGN_PULSE_ON + ALIGN_PULSE_OFF
        pulse_on = ALIGN_PULSE_ON <= 0 or (elapsed % period) < ALIGN_PULSE_ON

        side = "LEFT" if direction < 0 else "RIGHT"
        self.action = f"ALIGN_SPIN_{side}"

        boosting = now - self.align_spin_since < ALIGN_START_BOOST_TIME
        # 돌기 시작한 직후인지 (정렬 전용 시간)

        if pulse_on:
            self.spin(direction, ALIGN_START_BOOST_SPEED if boosting else ALIGN_SPIN_SPEED)
            # 정렬 전용 보정값 사용
        else:
            self.stop_motor()

    def finish_align(self, reason):

        self.stop_motor()

        elapsed = time.monotonic() - self.align_started
        print(
            f"\n[ALIGN {reason}] IR={self.ir} {elapsed:.2f}s"
            f" (방향 전환 {self.align_reversals}회)",
            flush=True
        )
        # OK 가 아닌 결과가 자주 나오면 정렬 출력값을 조정할 것

        if self.junction_cmd == "STRAIGHT":
            self.start_follow()
            # 센서가 이미 직진 팔 위에 있으므로 바로 라인트레이싱
            # (junction_armed 가 잠겨 있어 7이 보여도 교차로로 다시 인식하지 않음)

        elif self.junction_cmd == "AFTER_TURN":
            self.line_dir = self.align_hint
            self.steer_level = LV_SOFT
            self.start_follow(keep_direction=True)
            # 회전 후 정렬 끝 -> 라인트레이싱
            # 정렬이 덜 됐어도 라인을 놓치면 회전 반대쪽부터 찾도록 방향을 넘겨줌

        else:
            self.pre_turn_started = time.monotonic()
            self.action = "PRE_TURN_STOP"
            self.set_state(ST_J_PRE_TURN)
            # ver5: 바로 회전하지 않고 0 으로 잠깐 멈춤 (stop_motor 는 위에서 이미 함)

    def pre_turn_step(self, now):
        """회전 전 정지: PRE_TURN_SETTLE_TIME 동안 멈춰서 관성을 없앤 뒤 회전 시작"""

        self.stop_motor()

        if now - self.pre_turn_started < PRE_TURN_SETTLE_TIME:
            return

        self.start_turn(self.junction_cmd)

    # ======================================
    # 15. 교차로 좌우회전 (J_TURN) - 센서로 끝나는 회전
    # ======================================
    #
    #  정렬이 끝나면 가운데 센서는 직진 팔 위에 있다.
    #  LEAVE : 가운데 센서가 꺼질 때까지 돈다 (직진 팔을 벗어남)
    #  SEEK  : 다음 팔을 찾아 돌다가, 라인이 가운데 센서에만 있을 때(2) 멈춘다
    #          정렬된 상태에서 처음 만나는 팔 = 90도 옆 팔 = 목표
    #          옆 센서에도 걸친 상태(6/3)는 아직 덜 돈 것이라 계속 돈다
    #          관성으로 2 를 지나쳐 반대쪽(좌회전이면 3/1, 우회전이면 6/4)이 보이면 바로 멈춘다
    #          -> 회전 후 정렬이 반대로 되돌려 맞춤

    def start_turn(self, direction):

        self.turn_started = time.monotonic()
        self.turn_dir = -1 if direction == "LEFT" else 1
        self.turn_phase = "LEAVE"
        self.turn_off_since = None
        self.turn_seen_arm = False
        # SEEK 중 가운데 센서가 다음 팔을 한 번이라도 봤는지
        self.turn_seek_level = "FAST"
        # SEEK 감속 단계 (FAST -> NEAR -> FINAL, 되돌아가지 않음)
        self.turn_seek_value = None
        self.turn_seek_value_since = 0.0
        self.turn_kick_until = 0.0
        # 감속 중 정체 감지 / 부스트용

        self.action = "TURN_LEAVE_" + direction
        self.set_state(ST_J_TURN)

        self.spin(self.turn_dir, SPIN_START_BOOST_SPEED)
        # 멈춘 상태에서 출발하므로 처음 0.15초는 출발 보정 출력으로

    def turn_step(self, value, now):

        elapsed = now - self.turn_started

        if elapsed >= TURN_MAX_TIME:
            self.stop_all("TURN_TIMEOUT")
            return
            # 목표 팔을 못 찾음 -> 엉뚱한 곳으로 가지 않도록 정지 (w 로 다시 출발 가능)

        center_on = bool(value & 2)
        # 가운데 센서에 라인이 보이는지

        if self.turn_phase == "LEAVE":

            if elapsed >= SPIN_START_BOOST_TIME:
                self.spin(self.turn_dir, JUNCTION_TURN_SPEED)
                # 출발 보정이 끝나면 원래 LEAVE 출력으로 (같은 값이면 모터에 다시 보내지 않음)

            if center_on:
                self.turn_off_since = None
                return
                # 아직 직진 팔 위
                # ver8: ver7 의 '직진 팔 뒤 7 이면 벗어남으로 인정' 규칙은 롤백 (마름모 노드를 없애서 불필요)

            if self.turn_off_since is None:
                self.turn_off_since = now
                return

            if now - self.turn_off_since < TURN_LEAVE_CONFIRM_TIME:
                return
                # 잠깐 꺼진 것(잡음)인지 확인하는 중

            self.turn_phase = "SEEK"
            self.action = "TURN_SEEK"
            print(f"\n[TURN LEAVE OK] {elapsed:.2f}s", flush=True)

            self.spin(self.turn_dir, TURN_SEEK_SPEED)
            return

        # SEEK 단계
        if value == 7:
            return
            # 7 은 노드 위라서 팔이 아님

        passed = (
            self.turn_seen_arm
            and value != 2
            and (value == 0 or direction_from_ir(value) == -self.turn_dir)
        )
        # 팔을 본 뒤 라인이 회전 반대쪽 센서로 넘어가거나(3/1 또는 6/4) 아예 사라짐(0)
        # = 관성으로 2 를 지나침. 0 을 안 잡으면 다음 팔(180도)까지 돌아버림

        if center_on and direction_from_ir(value) in (0, self.turn_dir):
            self.turn_seen_arm = True
            # 다음 팔은 회전 방향 쪽에서 들어옴 (좌회전이면 6 -> 2). 반대쪽 값(3)은 직진 팔 꼬리일 수 있어서 제외

        if value != 2 and not passed:
            self.seek_slowdown(value, now, elapsed)
            return
            # 아직 2 가 아님 (덜 돌았거나 라인이 안 보임) -> 속도 조절하며 계속 회전

        self.stop_motor()

        result = "CENTER" if value == 2 else "PASSED"
        print(f"\n[TURN FOUND ARM {result}] IR={value} {elapsed:.2f}s", flush=True)
        # PASSED 가 자주 나오면 SEEK 출력이 빨라서 지나치는 것 -> TURN_SEEK_SPEED 낮추기

        self.action = "TURN_FINISHED"
        self.set_state(ST_J_SETTLE)
        self.settle_started = now

    def seek_slowdown(self, value, now, elapsed):
        """SEEK 중 다음 팔이 보이기 시작하면 단계적으로 감속 (관성으로 지나치지 않게)"""

        if direction_from_ir(value) == self.turn_dir:
            # 라인이 회전 방향 쪽에서 들어오는 중 (좌회전 4/6, 우회전 1/3)

            if value & 2:
                level = "FINAL"
                # 끝 센서 + 가운데 센서 (6/3) -> 거의 도착
            else:
                level = "NEAR"
                # 끝 센서만 (4/1) -> 다가오는 중

            if (self.turn_seek_level, level) in (("FAST", "NEAR"), ("FAST", "FINAL"), ("NEAR", "FINAL")):
                self.turn_seek_level = level
                print(f"\n[TURN SLOW {level}] IR={value} {elapsed:.2f}s", flush=True)
                # 더 느린 단계로만 바뀜 (다시 빨라지지 않음)

        if self.turn_seek_level == "FAST":
            self.spin(self.turn_dir, TURN_SEEK_SPEED)
            return

        # 감속 중: 센서값이 오래 안 바뀌면 바퀴가 멈춘 것 -> 짧게 부스트
        if value != self.turn_seek_value:
            self.turn_seek_value = value
            self.turn_seek_value_since = now

        elif now - self.turn_seek_value_since >= TURN_SEEK_STALL_TIME:
            self.turn_kick_until = now + TURN_SEEK_KICK_TIME
            self.turn_seek_value_since = now
            print(f"\n[TURN SEEK KICK] IR={value} {elapsed:.2f}s", flush=True)
            # 이게 자주 찍히면 감속 속도가 너무 낮은 것 -> NEAR/FINAL 속도 올리기

        if now < self.turn_kick_until:
            speed = SPIN_START_BOOST_SPEED
        elif self.turn_seek_level == "FINAL":
            speed = TURN_SEEK_FINAL_SPEED
        else:
            speed = TURN_SEEK_NEAR_SPEED

        self.action = f"TURN_SEEK_{self.turn_seek_level}"
        self.spin(self.turn_dir, speed)

    # ======================================
    # 16. 회전 후 안정화 -> 라인트레이싱
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if now - self.settle_started < TURN_SETTLE_TIME:
            return

        if ALIGN_AFTER_TURN:
            self.start_align("AFTER_TURN", hint=-self.turn_dir)
            return
            # 새 팔 위에서 한 번 더 정렬
            # 관성으로 라인을 지나쳤다면 라인은 회전 반대쪽 -> 그쪽을 힌트로

        self.line_dir = -self.turn_dir
        self.steer_level = LV_SOFT
        # 관성으로 라인을 지나쳤다면 라인은 회전 반대쪽에 있음
        # 라인을 놓쳤을 때 그쪽으로 찾도록 미리 넣어둠

        self.start_follow(keep_direction=True)
    # ======================================
    # 18-1. 후진 라인트레이싱 (R_DRIVE / R_STEER)
    # ======================================

    def start_reverse(self, boost=True, arm_next_junction=True):

        if arm_next_junction and self.ir != 7:
            self.junction_armed = True
            self.rearm_since = None
        # [통합] 섹터 위에서 후진 시작(관제 B, 키보드 x) -> 다음에 만나는 교차로 = 직전 노드이므로 바로 인식
        #   (교차로를 떠난 지 JUNCTION_MIN_GAP_TIME 안에 B 를 받아도 직전 노드를 지나치지 않게)
        #   교차로 오인식 복귀 / 후진 통과(R_EXIT) 이어가기는 arm_next_junction=False 로 ver12 그대로

        self.reverse_drive_since = time.monotonic()
        # ver12: 안전 정지(REVERSE_MAX_TIME) 기준 시각

        if boost:
            self.reverse_started = time.monotonic()
        # ver11: 멈춘 상태에서 시작하면 출발 보정. 후진 통과(R_EXIT) 중 이어서 시작할 때는 이미 굴러가므로 생략

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        self.line_dir = 0
        self.steer_level = LV_NONE

        if not self.junction_armed:
            self.junction_left_at = time.monotonic()
            # 후진으로 교차로를 떠나는 경우도 같은 최소 시간 적용

        self.action = "REVERSE_START"
        self.set_state(ST_R_DRIVE)

    def apply_reverse_steer(self, direction, level):
        """
        방향 / 조향 단계 -> 후진 출력 (모두 음수)
        direction < 0 : 라인이 왼쪽  -> 왼쪽 바퀴를 더 빠르게 후진 (앞부분이 왼쪽으로)
        direction > 0 : 라인이 오른쪽 -> 오른쪽 바퀴를 더 빠르게 후진
        """

        boost = 0
        if time.monotonic() - self.reverse_started < REVERSE_START_BOOST_TIME:
            boost = REVERSE_START_BOOST_SPEED - REVERSE_SPEED
        # ver11: 출발 직후에는 4바퀴 모두 같은 크기만큼 더 세게 후진 (좌우 차이 = 조향은 그대로)

        if direction == 0 or level not in REVERSE_STEER_PROFILE:

            speed = -(REVERSE_SPEED + boost)
            self.drive_wheels(speed, speed, speed, speed)
            return

        f_line, f_opp, r_line, r_opp = REVERSE_STEER_PROFILE[level]

        if direction < 0:
            fl, fr, rl, rr = -f_line, -f_opp, -r_line, -r_opp
        else:
            fl, fr, rl, rr = -f_opp, -f_line, -r_opp, -r_line

        fl, fr, rl, rr = fl - boost, fr - boost, rl - boost, rr - boost

        self.drive_wheels(fl, fr, rl, rr)

    def reverse_step(self, value, now):

        self.update_rearm(value, now)

        # ---------- IR == 7 : 교차로 ----------
        if value == 7:

            if self.junction_armed:
                self.enter_junction(now, reverse=True)
                return

            # 방금 처리한 교차로 위 -> 후진 직진 통과
            self.set_state(ST_R_DRIVE)
            self.line_dir = 0
            self.steer_level = LV_NONE
            self.action = "R_PASS_JUNCTION"
            self.apply_reverse_steer(0, LV_NONE)
            return

        # ---------- 그 외 (0~6) : 조향 없이 직선 후진 ----------
        # ver12: 후진 라인트레이싱(조향) 제거
        #   센서가 차 앞에 있어서 후진 중 조향하면 센서는 라인에 붙어도 차체가 점점 비스듬해짐 (원리상 수렴 안 함)
        #   곧게만 가면 출발할 때 기울어진 만큼만 일정하게 벗어나서 섹터 1칸은 이쪽이 더 정확함
        #   센서는 교차로(7) 감지에만 사용

        if now - self.reverse_drive_since >= REVERSE_MAX_TIME:
            self.stop_all("REVERSE_TIMEOUT")
            return

        self.set_state(ST_R_DRIVE)
        self.line_dir = 0
        self.steer_level = LV_NONE
        self.action = "R_STRAIGHT"
        self.apply_reverse_steer(0, LV_NONE)

    # ======================================
    # 18-2. 교차로 대기 -> 후진 직진 통과 (x)
    # ======================================

    def start_reverse_exit(self):

        self.exit_started = time.monotonic()
        self.exit_line_since = None
        self.r_exit_crossed = False

        self.line_dir = 0
        self.steer_level = LV_NONE

        # 센서가 교차로 가로선을 지나가는 동안 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.action = "REVERSE_EXIT"
        self.set_state(ST_R_EXIT)

        self.move_sides(-REVERSE_START_BOOST_SPEED, -REVERSE_START_BOOST_SPEED)
        # ver11: 멈춘 상태에서 출발하므로 처음에는 출발 보정 출력. reverse_exit_step 이 시간이 지나면 낮춤

    def reverse_exit_step(self, value, now):

        elapsed = now - self.exit_started

        if elapsed >= REVERSE_START_BOOST_TIME:
            self.move_sides(-REVERSE_SPEED, -REVERSE_SPEED)
        # ver11: 출발 보정 시간이 지나면 평소 후진 속도로

        if value == 7:

            # 센서가 교차로 가로선 위
            self.r_exit_crossed = True
            self.exit_line_since = None

        elif value in (1, 2, 3, 4, 5, 6):

            # 가로선을 지났거나 최소 시간이 지난 뒤 보이는 라인만 '뒤쪽 라인'으로 인정
            if self.r_exit_crossed or elapsed >= REVERSE_EXIT_MIN_TIME:

                if self.exit_line_since is None:

                    self.exit_line_since = now

                elif (
                    now - self.exit_line_since
                    >= EXIT_LINE_CONFIRM_TIME
                ):

                    print("\n[REVERSE EXIT LINE FOUND]", value)

                    # 교차로 재무장은 라인 위를 잠시 후진한 뒤 update_rearm 이 처리
                    self.start_reverse(boost=False, arm_next_junction=False)
                    self.reverse_step(value, now)
                    return

        else:

            self.exit_line_since = None

        if elapsed >= REVERSE_EXIT_MAX_TIME:
            self.stop_all("REVERSE_EXIT_NO_LINE")

    # ======================================
    # 18-3. 교차로 행동 실행 (route_exec / 키보드 공용)
    # ======================================

    def run_junction_command(self, cmd):
        """
        함수이름: run_junction_command
        기능: 교차로 대기(J_HOLD)에서 행동을 실행한다. route_exec(관제 경로)와 키보드 w/x/a/d가 같이 쓴다.
              S: (ALIGN_BEFORE_STRAIGHT면 정렬 후) 라인트레이싱 / L·R: (ALIGN_BEFORE_TURN이면 정렬 후) 회전 전 정지 -> 센서 회전
              B: 이 교차로를 빠져나가 이전 노드까지 직선 후진
        인자:
            cmd (str): "S" | "L" | "R" | "B"
        리턴값: None: 반환값 없음
        """

        if cmd == CMD_STRAIGHT:

            if ALIGN_BEFORE_STRAIGHT:
                self.start_align("STRAIGHT")
            else:
                self.junction_armed = False
                self.rearm_since = None
                self.start_follow()
                # 정렬 없이 바로 라인트레이싱 (같은 교차로를 다시 인식하지 않도록 잠금)

        elif cmd == CMD_BACK:

            self.start_reverse_exit()
            # 후진 통과는 정렬하지 않음

        elif cmd in (CMD_LEFT, CMD_RIGHT):

            direction = "LEFT" if cmd == CMD_LEFT else "RIGHT"

            if ALIGN_BEFORE_TURN:
                self.start_align(direction)
            else:
                self.junction_armed = False
                self.rearm_since = None
                self.junction_cmd = direction
                self.stop_motor()
                self.pre_turn_started = time.monotonic()
                self.action = "PRE_TURN_STOP"
                self.set_state(ST_J_PRE_TURN)
                # 정렬 없이 회전. 회전 전 정지(PRE_TURN_SETTLE_TIME)는 항상 거침
                # (관제가 도착 즉시 회전시키면 approach 관성이 남아 있을 수 있음)

    # ======================================
    # 18-4. 전방 비상정지 (live_cam.py 연동, 3-3 설정 참고)
    # ======================================

    def notify_drive_mode(self):
        """
        함수이름: notify_drive_mode
        기능: 지금 구동 방향을 전방 감시에 알린다. 후진 상태면 "B"(전방 정지 우회), 그 외는 "F".
        인자: 없음
        리턴값: None: 반환값 없음
        """

        if self.safety is None:
            return

        mode = "B" if self.state in REVERSE_STATES + (ST_R_EXIT,) else "F"

        if mode == self.drive_mode:
            return

        self.drive_mode = mode
        self.safety.set_drive_mode(mode)

    def estop_applies(self):
        """
        함수이름: estop_applies
        기능: 지금 상태가 비상정지를 적용하는 '전진' 동작인지 판단한다.
        인자: 없음
        리턴값: bool: 적용 대상이면 True
        """

        if self.state not in ESTOP_STATES:
            return False

        if self.state in (ST_J_VERIFY, ST_J_APPROACH) and self.junction_reverse:
            return False
            # 후진으로 도착한 교차로의 위치 맞춤 전진은 제외 (교착 방지)

        if self.state in (ST_J_VERIFY, ST_J_APPROACH) and self.next_junction_action() in ESTOP_SKIP_ENTRY_ACTIONS:
            return False
            # [대안 B] 이번 교차로에서 회전(L/R)·후진(B)할 예정이면 정면(직진 방향) 섹터에는 들어가지 않으므로
            #   진입 중 정면 장애물로 멈추지 않음. 직진(S)·정지(P)·받은 경로 없음은 지금처럼 비상정지

        return True

    def next_junction_action(self):
        """
        함수이름: next_junction_action
        기능: 지금 들어가는 교차로에서 실행할 행동을 엿본다. 목록은 바꾸지 않는다.
              교차로 확인([훅 2]) 뒤에는 이 교차로 행동이 이미 목록에서 꺼내져 route_exec 에 보관되므로 그것을,
              확인 전(J_VERIFY)에는 관제 경로 목록의 맨 앞을 본다.
        인자: 없음
        리턴값: str | None: "S"/"L"/"R"/"B"/"P", 목록이 비었거나 알 수 없으면 None
        """

        ex = route_exec.executor._executor

        if getattr(ex, "_confirmed", False):
            held = getattr(ex, "_held", None)
            return held[1] if held else None
            # 확인 후(J_APPROACH): 꺼내 둔 이 교차로 행동. 리스트가 빈 채로 확인했으면 None

        try:
            queue = ex.rx.snapshot().get("queue") or []
        except Exception:
            return None

        if not queue:
            return None

        return queue[0][1]

    def update_estop(self, now):
        """
        함수이름: update_estop
        기능: 매 주기 전방 감시 결과를 반영한다. 전진 동작 중 장애물이면 모터만 정지하고,
              사라지면 멈춘 시간만큼 타이머를 미룬 뒤 출발 보정과 함께 하던 동작을 이어간다.
        인자:
            now (float): 현재 시각 (time.monotonic)
        리턴값:
            bool: True 면 비상정지 중이므로 이번 주기 상태별 실행을 건너뜀
        """

        want = (
            self.safety is not None
            and self.safety.should_stop_motor
            and self.estop_applies()
        )

        if self.estop_active:

            if not self.estop_applies():

                if self.state in ESTOP_STATES:
                    self.resume_from_estop(now)
                    return False
                    # 같은 진입 동작인데 새 경로로 다음 행동이 L/R/B 가 됨 -> 멈춘 시간만큼 타이머를 미루고 이어서 진입

                self.estop_active = False
                self.estop_since = None

                print(f"\n[ESTOP RELEASED BY STATE CHANGE] state={self.state}", flush=True)
                # 비상정지 중 관제 명령으로 다른 동작이 됨 (B -> 후진, STOP -> 정지 등)
                return False

            if want:
                return True

            self.resume_from_estop(now)
            return False

        if want:

            self.stop_motor()

            self.estop_active = True
            self.estop_since = now

            reason = getattr(self.safety, "stop_reason", "전방 장애물")
            print(
                f"\n[ESTOP] {reason} -> 정지 (state={self.state}, 경로 유지)",
                flush=True
            )
            return True

        return False

    def resume_from_estop(self, now):
        """
        함수이름: resume_from_estop
        기능: 비상정지 해제. 멈춘 시간만큼 시각 값을 뒤로 미루고, 라인트레이싱은 출발 보정 기준 시각을
              지금으로 잡아 출발 보정을 다시 걸며, 교차로 중심 맞추기는 전진 출력을 다시 건다.
        인자:
            now (float): 현재 시각 (time.monotonic)
        리턴값: None: 반환값 없음
        """

        paused = now - self.estop_since

        for name in ESTOP_TIMER_FIELDS:

            value = getattr(self, name)

            if value is not None:
                setattr(self, name, value + paused)

        self.estop_active = False
        self.estop_since = None

        if self.state in FOLLOW_STATES:

            self.follow_started = now
            # 완전히 선 상태에서 다시 출발 -> START_BOOST_TIME 동안 출발 보정 (다음 follow_step 이 출력 계산)

        elif self.state == ST_J_APPROACH and self.approach_duration > 0:

            self.move_sides(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED)

        # J_VERIFY 는 원래 정지 상태라 타이머만 이어감

        print(
            f"\n[ESTOP CLEAR] {paused:.2f}s 정지 후 재개 (state={self.state})",
            flush=True
        )

    # ======================================
    # 19. 키보드 제어
    # ======================================

    def handle_key(self, key):

        key = key.lower()

        # 종료
        if key == "q":

            self.stop_motor()
            return False

        # 언제든 즉시 정지
        if key == "s":

            self.stop_all("MANUAL_STOP")
            return True

        # 정지 상태에서 시작 (IR=0이어도 허용)
        if self.state == ST_STOP:

            if key == "w":

                self.junction_armed = True
                self.rearm_since = None

                self.start_follow()

                if self.ir == 0:
                    print("\n[START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[START ON JUNCTION]", flush=True)

            elif key == "x":

                if self.ir == 7:

                    print("\n[REVERSE START ON JUNCTION] -> exit, then reverse to previous node", flush=True)
                    self.start_reverse_exit()
                    # ver11: 교차로 위 -> 이 교차로를 빠져나간 뒤 이전 노드까지 후진 (J_HOLD 의 x 와 같음)

                else:

                    self.junction_armed = True
                    self.rearm_since = None

                    self.start_reverse()
                    # ver11: 섹터 위 -> 다음 교차로를 만날 때까지 후진

                    if self.ir == 0:
                        print("\n[REVERSE START WITH IR=0]", flush=True)

            return True

        # 교차로 대기 상태 (관제 경로와 같은 함수 run_junction_command 사용)
        if self.state == ST_J_HOLD:

            cmd = {"w": CMD_STRAIGHT, "x": CMD_BACK, "a": CMD_LEFT, "d": CMD_RIGHT}.get(key)

            if cmd is not None:
                self.run_junction_command(cmd)
            # ver6: 직진 전 / 회전 전 정렬은 ALIGN_BEFORE_STRAIGHT / ALIGN_BEFORE_TURN 으로 켜고 끔

            return True

        return True

    # ======================================
    # 20. 상태 로그
    # ======================================

    def print_status(self, now):

        if (
            now - self.last_print
            < PRINT_INTERVAL
        ):
            return

        if self.last_motor is None:
            motor_text = "None"
        else:
            fl, fr, rl, rr = self.last_motor
            motor_text = f"F({fl},{fr}) R({rl},{rr})"

        if self.loop_count:
            loop_text = (
                f"{self.loop_sum / self.loop_count * 1000:.1f}"
                f"/{self.loop_max * 1000:.1f}ms"
            )
        else:
            loop_text = "-"
        # 지난 출력 이후 반복 주기의 평균/최대 (밀리초)

        print(
            f"RAW={self.raw} | "
            f"IR={self.ir} | "
            f"STATE={self.state:<10} | "
            f"ESTOP={'Y' if self.estop_active else '-'} | "
            f"ACTION={self.action:<20} | "
            f"DIR={self.line_dir:>2} | "
            f"MOTOR={motor_text} | "
            f"LOOP={loop_text}",
            flush=True
        )

        self.last_print = now

        self.loop_sum = 0.0
        self.loop_count = 0
        self.loop_max = 0.0
        # 다음 출력 구간을 위해 초기화

    def record_loop(self, now):
        """반복 한 바퀴가 실제로 걸린 시간 기록 (로그의 LOOP 표시용)"""

        if self.loop_prev is not None:
            dt = now - self.loop_prev
            self.loop_sum += dt
            self.loop_count += 1
            self.loop_max = max(self.loop_max, dt)

        self.loop_prev = now

    # ======================================
    # 21. 종료
    # ======================================

    def close(self):

        self.stop_motor()

        if hasattr(self.motor, "close"):
            self.motor.close()

        if hasattr(self.infrared, "close"):
            self.infrared.close()



# ==========================================
# 22. 메인 실행
# ==========================================

# ======================================
# 20. 침입 부저 (buzzer.py, GPIO17)
# ======================================
#  장애물 때문에 전방 비상정지로 멈춘 동안(car.estop_active + 침입 확인)에만 짧게 반복해 울린다.
#  감시 연결 끊김으로 전진이 막힌 경우, 회전·후진·대기, 교차로 진입 중 L/R/B 등 비상정지가 적용되지 않는 상황은 울리지 않는다.
#  주행 루프를 막지 않도록 별도 스레드에서 켜고 끈다.

BUZZER_ENABLE = True
# False 로 두면 부저 없이 주행 (명령행 --no-buzzer 와 같음)

BUZZER_ON_TIME = 0.1
BUZZER_OFF_TIME = 0.2
# 침입 동안 0.1초 울림 / 0.2초 쉼 반복 (삐- 삐- 삐-)

BUZZER_POLL_INTERVAL = 0.05


class IntrusionBuzzer:
    """
    클래스이름: IntrusionBuzzer
    기능: 장애물에 의한 전방 비상정지 중(active_getter() True + 전방 감시 intrusion_alarm True)에만 부저를 짧게 반복해 울리는 스레드.
          부저를 만들 수 없으면(gpiozero 없음, GPIO17 사용 중 등) 경고만 남기고 부저 없이 주행한다.
    주요속성:
        safety (RemoteSafety): intrusion_alarm 을 가진 전방 감시 연결
        buzzer (object | None): set_state(bool)/close() 를 가진 부저
        thread (threading.Thread | None): 부저 스레드
    """

    def __init__(self, safety, buzzer=None, active_getter=None):
        """
        함수이름: __init__
        기능: 부저를 준비한다 (start 에서 스레드 시작).
        인자:
            safety (RemoteSafety): 전방 감시 연결
            buzzer (object | None): 부저 (None 이면 buzzer.Buzzer 생성, 테스트용 주입 가능)
            active_getter (callable | None): 비상정지 중이면 True 를 돌려주는 함수 (car.estop_active 연결, None 이면 침입만 봄)
        리턴값: None: 반환값 없음
        """

        self.safety = safety
        self.active_getter = active_getter
        self.buzzer = buzzer
        self.thread = None
        self._stop = threading.Event()

        if self.buzzer is None:
            try:
                from buzzer import Buzzer
                self.buzzer = Buzzer()
            except Exception as exc:
                print(f"\n[BUZZER] 부저를 쓸 수 없어 부저 없이 주행합니다: {exc}", flush=True)
                self.buzzer = None

    def start(self):
        """
        함수이름: start
        기능: 부저 스레드를 시작한다. 부저가 없으면 아무것도 하지 않는다.
        인자: 없음
        리턴값: bool: 시작했으면 True
        """

        if self.buzzer is None:
            return False

        self.thread = threading.Thread(target=self._loop, name="intrusion-buzzer", daemon=True)
        self.thread.start()
        return True

    def _alarm(self):
        """
        함수이름: _alarm
        기능: 지금 울려야 하는지 판단한다 (감시 연결 오류는 울리지 않음으로 처리).
        인자: 없음
        리턴값: bool: 울려야 하면 True
        """

        try:
            if self.active_getter is not None and not self.active_getter():
                return False
                # 비상정지로 멈춘 상태가 아니면 울리지 않음
            return bool(self.safety.intrusion_alarm)
            # 비상정지 중이라도 감시 끊김이 원인이면 울리지 않음 (장애물일 때만)
        except Exception:
            return False

    def _loop(self):
        """
        함수이름: _loop
        기능: 종료 전까지 침입 여부를 보며 부저를 반복해 울리고, 끝나면 끈 뒤 GPIO 를 놓는다 (스레드 본체).
        인자: 없음
        리턴값: None: 반환값 없음
        """

        try:
            while not self._stop.is_set():
                if self._alarm():
                    self.buzzer.set_state(True)
                    self._stop.wait(BUZZER_ON_TIME)
                    self.buzzer.set_state(False)
                    self._stop.wait(BUZZER_OFF_TIME)
                else:
                    self._stop.wait(BUZZER_POLL_INTERVAL)
        except Exception as exc:
            print(f"\n[BUZZER] 부저 제어 오류로 부저를 멈춥니다: {exc}", flush=True)
        finally:
            try:
                self.buzzer.set_state(False)
                self.buzzer.close()
            except Exception:
                pass

    def close(self):
        """
        함수이름: close
        기능: 부저 스레드를 멈추고, 부저를 끈 뒤 GPIO 를 놓을 때까지 잠깐 기다린다 (울리는 채로 종료 방지).
        인자: 없음
        리턴값: None: 반환값 없음
        """

        self._stop.set()

        if self.thread is not None:
            self.thread.join(timeout=1.0)


def parse_args(argv=None):
    """
    함수이름: parse_args
    기능: 명령행 옵션을 읽는다.
    인자:
        argv (list | None): 옵션 목록 (None 이면 sys.argv)
    리턴값: argparse.Namespace: 옵션 값
    """

    parser = argparse.ArgumentParser(description="파이카 주행(ver12 센서 회전) + 관제 통신(v0.7) + 전방 비상정지(live_cam.py 연동)")

    parser.add_argument("--no-net", action="store_true", help="관제 통신 없이 키보드만 사용")
    parser.add_argument("--broker", default=MQTT_BROKER_IP, help="MQTT 브로커 주소 (관제 Pi)")
    parser.add_argument("--mqtt-port", type=int, default=MQTT_PORT, help="MQTT 브로커 포트")
    parser.add_argument("--no-safety", action="store_true",
                        help="전방 비상정지 끄기 (live_cam.py 없이 주행 테스트할 때만)")
    parser.add_argument("--no-buzzer", action="store_true", help="침입 부저 끄기")

    return parser.parse_args(argv)


def main(argv=None):
    """
    함수이름: main
    기능: 주행 루프. 센서 -> 키보드 -> route_exec.tick -> 비상정지 -> 상태별 실행 순서로 매 주기(SENSOR_INTERVAL) 처리한다.
    인자:
        argv (list | None): 명령행 옵션 (None 이면 sys.argv)
    리턴값: None: 반환값 없음
    """

    args = parse_args(argv)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    use_net = NET_ENABLE and not args.no_net
    use_safety = SAFETY_ENABLE and not args.no_safety

    car = None
    safety = None
    buzzer = None
    net_started = False
    fd = None
    old_settings = None

    try:

        car = Car()

        if use_safety:
            safety = RemoteSafety(stale_timeout=SAFETY_STALE_TIMEOUT)
            safety.start()
            car.safety = safety
            car.notify_drive_mode()
            # live_cam.py 접속 전·끊김 중에는 전진이 막힘 (후진은 허용)

            if BUZZER_ENABLE and not args.no_buzzer:
                buzzer = IntrusionBuzzer(safety, active_getter=lambda: car.estop_active)
                if not buzzer.start():
                    buzzer = None
                # 장애물에 의한 비상정지 동안에만 부저 반복

        if use_net:
            cmd_receiver.start(args.broker, args.mqtt_port)
            status_reporter.start(
                args.broker,
                args.mqtt_port,
                state_getter=lambda: route_exec.report_state(car),
            )
            net_started = True
            # 상태 보고: 0.5초마다 + 바뀌는 즉시 (비상정지 중이면 STOP)

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        print("====================================")
        print(" ALIGN + SENSOR TURN ver12 (MQTT v0.7)")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Align spin:", ALIGN_SPIN_SPEED,
              "| pulse:", ALIGN_PULSE_ON, "/", ALIGN_PULSE_OFF,
              "| creep:", ALIGN_CREEP_SPEED)
        print("Align before straight/turn/after turn:",
              ALIGN_BEFORE_STRAIGHT, ALIGN_BEFORE_TURN, ALIGN_AFTER_TURN)
        print("Turn leave:", JUNCTION_TURN_SPEED,
              "| seek:", TURN_SEEK_SPEED,
              "| max:", TURN_MAX_TIME)
        print("Reverse:", REVERSE_SPEED, "| max:", REVERSE_MAX_TIME)
        print("====================================")
        print("w=START / STRAIGHT   x=REVERSE")
        print("a=LEFT   d=RIGHT   s=STOP   q=QUIT")
        print("====================================")
        if use_net:
            print(f"관제 통신: MQTT {args.broker}:{args.mqtt_port} "
                  f"({cmd_receiver.CMD_TOPIC} / {status_reporter.STATUS_TOPIC})")
        else:
            print("관제 통신: 꺼짐 (키보드만)")
        print("전방 비상정지:", "켜짐 (live_cam.py 연동)" if use_safety else "꺼짐")
        print("침입 부저:", "켜짐 (장애물 비상정지 중, GPIO17)" if buzzer is not None else "꺼짐")
        print("====================================")

        running = True

        while running:

            now = time.monotonic()

            car.record_loop(now)
            # 직전 바퀴부터 지금까지 걸린 시간 기록

            # 센서 읽기
            car.raw = car.infrared.read_all_infrared()
            car.ir = correct_ir(car.raw)

            # 키보드 입력 (수동 테스트용)
            if fd is not None:

                readable, _, _ = select.select([sys.stdin], [], [], 0)

                if readable:

                    key = sys.stdin.read(1)

                    running = car.handle_key(key)

                    if not running:
                        break

            # [훅 2] 관제 계획 수락·거부 + start_cmd 실행 + 정렬·회전 중 보류 행동 실행
            route_exec.tick(car)

            # 전방 비상정지 (전진 동작 중 장애물이면 이번 주기 실행을 건너뜀)
            if car.update_estop(now):
                car.print_status(now)
                time.sleep(SENSOR_INTERVAL)
                continue

            # 상태별 실행
            state = car.state

            if state in FOLLOW_STATES:
                car.follow_step(car.ir, now)

            elif state == ST_J_VERIFY:
                car.verify_junction(car.ir, now)

            elif state == ST_J_APPROACH:
                car.approach_step(now)
                # 교차로 중심에 멈추면 [훅 1] route_exec.on_junction(car) 호출

            elif state == ST_J_ALIGN:
                car.align_step(car.ir, now)

            elif state == ST_J_PRE_TURN:
                car.pre_turn_step(now)

            elif state == ST_J_TURN:
                car.turn_step(car.ir, now)

            elif state == ST_J_SETTLE:
                car.settle_step(now)

            elif state in REVERSE_STATES:
                car.reverse_step(car.ir, now)

            elif state == ST_R_EXIT:
                car.reverse_exit_step(car.ir, now)

            # STOP / J_HOLD 는 정지 유지

            car.print_status(now)

            time.sleep(SENSOR_INTERVAL)

    except KeyboardInterrupt:

        print("\n[INTERRUPTED]")

    except Exception:

        traceback.print_exc()

    finally:

        if car is not None:
            car.close()

        if net_started:
            status_reporter.stop()
            cmd_receiver.stop()

        if buzzer is not None:
            buzzer.close()

        if safety is not None:
            safety.close()

        if fd is not None and old_settings is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        print("\n[MOTORS STOPPED]")


if __name__ == "__main__":
    main()
