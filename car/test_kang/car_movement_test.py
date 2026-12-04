"""
car_movement_test.py

동작(S/B/L/R)과 시간(초)을 입력하면 그 시간만큼만 차를 움직이고 멈추는 테스트 코드.
움직이는 동안 적외선 센서값이 바뀌는 순간을 시간과 함께 출력한다.
  -> L 0.35 처럼 돌려보고, 가운데 센서(2)가 라인을 몇 초에 다시 잡는지 확인하는 용도

실행: 차량 Pi 에서 motor.py / infrared.py 가 있는 폴더에 이 파일을 넣고
      python3 car_movement_test.py

입력 형식: <동작> <초> [출력]
  S 0.5        직진 0.5초
  B 0.5        후진 0.5초
  L 0.35       제자리 좌회전 0.35초
  R 0.35       제자리 우회전 0.35초
  L 0.35 1200  출력을 1200 으로 바꿔서 좌회전 (생략하면 기본값)
  M 0.5 -1800 1500   왼쪽/오른쪽 바퀴 출력을 직접 지정 (음수 = 역회전)
  q            종료
"""

import time

from motor import Ordinary_Car
from infrared import Infrared
# car_control_mqtt_ver1.py 와 같은 Freenove 모듈 사용


# 기본 출력값: car_control_mqtt_ver1.py 와 같은 값으로 맞춤
FORWARD_SPEED = 450
# 직진 (ver1 FORWARD_SPEED)
REVERSE_SPEED = 400
# 후진 (ver1 REVERSE_SPEED)
TURN_SPEED = 1520
# 제자리 회전 (ver1 JUNCTION_TURN_SPEED)
TURN_FORWARD_BIAS = 150
# 회전할 때 양쪽에 더하는 전진 보정 (ver1 JUNCTION_TURN_FORWARD_BIAS)

MAX_DURATION = 5.0
# 오타로 50초 같은 값이 들어가도 차가 멀리 가지 않게 막는 상한
MAX_POWER = 4000
# 모터 출력 상한 (Freenove 모터 최대값 4095 근처)

SENSOR_INTERVAL = 0.02
# 센서를 읽는 주기 (ver1 과 동일)
REVERSE_SENSOR = True
# ver1 과 동일하게 센서 좌우를 뒤집어서 4=왼쪽, 2=가운데, 1=오른쪽 으로 맞춤


def correct_ir(value):
    # ver1 의 correct_ir 과 같은 계산 (왼쪽/오른쪽 비트 교환)
    if not REVERSE_SENSOR:
        return value
    return ((value & 1) << 2) | (value & 2) | ((value & 4) >> 2)


def ir_text(value):
    # 센서값을 사람이 보기 쉬운 모양으로 바꿈. 예) 6 -> "6 (■■□)"
    dots = "".join("■" if value & bit else "□" for bit in (4, 2, 1))
    return f"{value} ({dots})"


def side_power(action, power):
    # 동작 하나를 (왼쪽 바퀴 출력, 오른쪽 바퀴 출력) 으로 바꿈
    if action == "S":
        return power, power
    if action == "B":
        return -power, -power
    if action == "L":
        return -power + TURN_FORWARD_BIAS, power + TURN_FORWARD_BIAS
        # 왼쪽 바퀴 뒤로, 오른쪽 바퀴 앞으로 -> 반시계 방향 제자리 회전
    if action == "R":
        return power + TURN_FORWARD_BIAS, -power + TURN_FORWARD_BIAS
        # 반대로 시계 방향
    raise ValueError(action)


DEFAULT_POWER = {"S": FORWARD_SPEED, "B": REVERSE_SPEED, "L": TURN_SPEED, "R": TURN_SPEED}
# 출력값을 따로 입력하지 않았을 때 쓰는 값


def parse_manual(parts):
    # M <초> <왼쪽> <오른쪽> -> (초, 왼쪽, 오른쪽). 형식이 틀리면 None
    if len(parts) != 4:
        return None
    try:
        duration = float(parts[1])
        left, right = int(parts[2]), int(parts[3])
    except ValueError:
        return None
    if not (0 < duration <= MAX_DURATION):
        return None
    if abs(left) > MAX_POWER or abs(right) > MAX_POWER:
        return None
    return duration, left, right


def parse(line):
    # 입력 한 줄을 (동작, 초, 출력) 으로 해석. 형식이 틀리면 None
    parts = line.split()
    if len(parts) not in (2, 3):
        return None
    action = parts[0].upper()
    if action not in DEFAULT_POWER:
        return None
    try:
        duration = float(parts[1])
        power = int(parts[2]) if len(parts) == 3 else DEFAULT_POWER[action]
    except ValueError:
        return None
    if not (0 < duration <= MAX_DURATION) or not (0 < power <= MAX_POWER):
        return None
    return action, duration, power


def run(motor, infrared, action, duration, left, right):
    # 정해진 시간 동안 움직이면서 센서값이 바뀔 때마다 출력하고, 끝나면 정지
    print(f"\n▶ {action} {duration}초  (왼쪽 {left}, 오른쪽 {right})")

    last = None
    start = time.monotonic()
    motor.set_motor_model(left, left, right, right)
    # set_motor_model(왼앞, 왼뒤, 오앞, 오뒤) 순서

    try:
        while True:
            elapsed = time.monotonic() - start
            if elapsed >= duration:
                break
            value = correct_ir(infrared.read_all_infrared())
            if value != last:
                print(f"  {elapsed:5.2f}s  IR {ir_text(value)}")
                last = value
                # 같은 값이 계속되면 출력하지 않고, 바뀌는 순간만 기록
            time.sleep(SENSOR_INTERVAL)
    finally:
        motor.set_motor_model(0, 0, 0, 0)
        # 시간이 끝나든, Ctrl+C 로 끊든, 오류가 나든 반드시 정지

    time.sleep(0.3)
    # 관성으로 밀리는 것까지 기다린 뒤 최종 센서값 확인
    final = correct_ir(infrared.read_all_infrared())
    print(f"■ 정지. 멈춘 뒤 센서값 IR {ir_text(final)}")


def main():
    motor = Ordinary_Car()
    infrared = Infrared()
    print(__doc__)

    try:
        while True:
            line = input("\n동작 입력 > ").strip()
            if line.lower() == "q":
                break
            if not line:
                continue
            if line.split()[0].upper() == "M":
                manual = parse_manual(line.split())
                if manual is None:
                    print(f"형식 오류. 예) M 0.5 -1800 1500 (초는 0~{MAX_DURATION}, 출력은 ±{MAX_POWER} 이내)")
                    continue
                duration, left, right = manual
                run(motor, infrared, "M", duration, left, right)
                continue
                # 좌우 출력을 그대로 사용 (전진 보정 없음)
            parsed = parse(line)
            if parsed is None:
                print(f"형식 오류. 예) L 0.35 / S 0.5 1000 (초는 0~{MAX_DURATION}, 출력은 1~{MAX_POWER})")
                continue
            action, duration, power = parsed
            run(motor, infrared, action, duration, *side_power(action, power))
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        motor.set_motor_model(0, 0, 0, 0)
        # 프로그램이 어떻게 끝나든 모터 정지
        if hasattr(motor, "close"):
            motor.close()
        if hasattr(infrared, "close"):
            infrared.close()


if __name__ == "__main__":
    main()
