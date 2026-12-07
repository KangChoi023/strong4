"""
모듈이름: test_car_integration.py
역할: 파이카 주행 모듈(car_control_mqtt.py)과 route_exec·control_mqtt(MQTT 규약 v0.7)·전방 비상정지 연동을
      하드웨어 없이(가짜 모터/적외선 센서/안전 제어기) 검증합니다.
주요구성:
    - FakeOrdinaryCar / FakeInfrared (테스트용 더미 클래스): Freenove motor/infrared 대체
    - FakeSafety (테스트용 더미 클래스): SafetyController의 should_stop_motor / set_drive_mode 대체
    - TestCarRouteExecIntegration (테스트클래스): 훅 2곳(tick / on_junction)으로 계획 수락·교차로 행동 실행 검증
    - TestCarEmergencyStop (테스트클래스): 전진 동작 비상정지·타이머 동결·회전 제외·후진 우회 검증
연동모듈:
    - car_control_mqtt.py, route_exec.executor, control_mqtt.cmd_receiver
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time
import types
import unittest

PICAR_ROOT = Path(__file__).resolve().parent.parent
if str(PICAR_ROOT) not in sys.path:
    sys.path.insert(0, str(PICAR_ROOT))


class FakeOrdinaryCar:
    """
    클래스이름: FakeOrdinaryCar
    기능: Freenove Ordinary_Car 대체. 마지막 모터 출력만 기록합니다.
    주요속성:
        last (tuple): 마지막 set_motor_model 인자 (d1, d2, d3, d4)
    """

    def __init__(self) -> None:
        """
        함수이름: __init__
        기능: 출력 기록을 초기화합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.last = (0, 0, 0, 0)

    def set_motor_model(self, d1: int, d2: int, d3: int, d4: int) -> None:
        """
        함수이름: set_motor_model
        기능: 모터 출력을 기록합니다.
        인자:
            d1 (int): 왼쪽 앞 출력
            d2 (int): 왼쪽 뒤 출력
            d3 (int): 오른쪽 앞 출력
            d4 (int): 오른쪽 뒤 출력
        리턴값:
            None: 반환값 없음
        """
        self.last = (d1, d2, d3, d4)


class FakeInfrared:
    """
    클래스이름: FakeInfrared
    기능: Freenove Infrared 대체. 지정한 센서값을 그대로 돌려줍니다.
    주요속성:
        value (int): read_all_infrared 반환값
    """

    def __init__(self) -> None:
        """
        함수이름: __init__
        기능: 센서값을 0으로 초기화합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.value = 0

    def read_all_infrared(self) -> int:
        """
        함수이름: read_all_infrared
        기능: 저장된 센서값을 반환합니다.
        인자:
            없음
        리턴값:
            int: 센서값
        """
        return self.value


class FakeSafety:
    """
    클래스이름: FakeSafety
    기능: picar_safety.SafetyController 대체. 정지 여부를 직접 지정하고 구동 방향 알림을 기록합니다.
    주요속성:
        should_stop_motor (bool): 전방 장애물로 모터를 세워야 하면 True
        modes (list): set_drive_mode로 받은 방향 기록
    """

    def __init__(self) -> None:
        """
        함수이름: __init__
        기능: 정지 없음 상태로 초기화합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.should_stop_motor = False
        self.modes = []

    def set_drive_mode(self, mode: str) -> None:
        """
        함수이름: set_drive_mode
        기능: 구동 방향 알림을 기록하고, 후진("B")이면 실제 제어기처럼 전방 정지를 우회합니다.
        인자:
            mode (str): "F" | "B"
        리턴값:
            None: 반환값 없음
        """
        self.modes.append(mode)
        if mode == "B":
            self.should_stop_motor = False


sys.modules["motor"] = types.SimpleNamespace(Ordinary_Car=FakeOrdinaryCar)
sys.modules["infrared"] = types.SimpleNamespace(Infrared=FakeInfrared)

import car_control_mqtt as ccm  # noqa: E402
import route_exec  # noqa: E402
from route_exec import executor  # noqa: E402
from control_mqtt.cmd_receiver import CmdReceiver  # noqa: E402


def _path(plan_id: int, base: int, start: str, nodes: list, cmds: list) -> str:
    """
    함수이름: _path
    기능: v0.7 PATH 명령 JSON 문자열을 만듭니다.
    인자:
        plan_id (int): 계획 번호
        base (int): base_node_seq
        start (str): start_cmd
        nodes (list): 교차로 순서
        cmds (list): 교차로별 행동
    리턴값:
        str: JSON 문자열
    """
    return json.dumps({"cmd_type": "PATH", "plan_id": plan_id, "base_node_seq": base,
                       "start_cmd": start, "nodes": nodes, "commands": cmds})


class _CarTestBase(unittest.TestCase):
    """
    클래스이름: _CarTestBase
    기능: 매 테스트마다 새 Car·수신기·실행기를 만들어 route_exec 모듈 기본 실행기를 교체하는 공통 기반입니다.
    주요속성:
        car (Car): 가짜 하드웨어를 쓰는 차량 객체
        rx (CmdReceiver): 테스트 전용 명령 수신기
        safety (FakeSafety): 가짜 전방 안전 제어기
    """

    def setUp(self) -> None:
        """
        함수이름: setUp
        기능: 새 Car, CmdReceiver, RouteExecutor, FakeSafety를 준비하고 출력을 숨깁니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._orig_exec = executor._executor
        self.rx = CmdReceiver()
        executor._executor = executor.RouteExecutor(rx=self.rx)
        self.car = ccm.Car()
        self.safety = FakeSafety()
        self.car.safety = self.safety
        self.car.notify_drive_mode()
        ccm.print = lambda *a, **k: None

    def tearDown(self) -> None:
        """
        함수이름: tearDown
        기능: route_exec 기본 실행기와 print를 원래대로 돌립니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        executor._executor = self._orig_exec
        del ccm.print


class TestCarRouteExecIntegration(_CarTestBase):
    """
    클래스이름: TestCarRouteExecIntegration
    기능: 메인 루프 훅(route_exec.tick)과 교차로 훅(route_exec.on_junction)이 v0.7 규칙대로 동작하는지 검증합니다.
    주요속성:
        없음
    """

    def test_accept_start_on_n1_then_junction_pop(self) -> None:
        """
        함수이름: test_accept_start_on_n1_then_junction_pop
        기능: N1 교차로 위 정지 상태에서 PATH(start S)를 수락해 탈출하고, 다음 교차로 도착 시 R을 실행하며
              node_seq·passed_node·보고 상태가 맞는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.ir = 7
        self.rx.handle_payload(_path(100, 0, "S", ["N2", "N6"], ["R", "P"]))
        route_exec.tick(self.car)
        self.assertEqual(self.car.state, ccm.ST_J_EXIT)
        self.assertEqual(self.rx.snapshot()["plan_id"], 100)

        self.car.junction_reverse = False
        self.car.start_approach()
        self.car.approach_step(time.monotonic() + 10.0)
        self.assertEqual(self.car.state, ccm.ST_J_TURN)
        snap = self.rx.snapshot()
        self.assertEqual((snap["current_node"], snap["node_seq"]), ("N2", 1))
        self.assertEqual(route_exec.report_state(self.car), "MOVING")

    def test_turn_in_sector_rejected_keeps_plan(self) -> None:
        """
        함수이름: test_turn_in_sector_rejected_keeps_plan
        기능: 섹터 주행 중 start_cmd L은 TURN_OUTSIDE_JUNCTION으로 거부되고 기존 계획이 유지되는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.ir = 7
        self.rx.handle_payload(_path(100, 0, "S", ["N2"], ["P"]))
        route_exec.tick(self.car)
        self.car.start_follow()
        self.rx.handle_payload(_path(101, 0, "L", ["N3"], ["P"]))
        route_exec.tick(self.car)
        snap = self.rx.snapshot()
        self.assertEqual(snap["last_reject"], {"plan_id": 101, "reason": "TURN_OUTSIDE_JUNCTION"})
        self.assertEqual(snap["plan_id"], 100)


class TestCarEmergencyStop(_CarTestBase):
    """
    클래스이름: TestCarEmergencyStop
    기능: 전진 동작 비상정지(모터만 정지·경로 유지), 타이머 동결 후 재개, 제자리 회전 제외, 후진 우회를 검증합니다.
    주요속성:
        없음
    """

    def test_approach_freezes_and_resumes_remaining_time(self) -> None:
        """
        함수이름: test_approach_freezes_and_resumes_remaining_time
        기능: 교차로 중심 맞추기 전진 중 비상정지하면 모터가 멈추고 STOP으로 보고되며,
              해제 시 멈춘 시간만큼 타이머가 미뤄지고 출발 보정과 함께 전진 출력이 다시 걸리는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.junction_reverse = False
        self.car.start_approach()
        t0 = self.car.approach_started
        self.safety.should_stop_motor = True
        self.assertTrue(self.car.update_estop(t0 + 0.1))
        self.assertEqual(self.car.last_motor, (0, 0, 0, 0))
        self.assertEqual(self.car.state, ccm.ST_J_APPROACH)
        self.assertEqual(route_exec.report_state(self.car), "STOP")

        self.assertTrue(self.car.update_estop(t0 + 3.0))
        self.safety.should_stop_motor = False
        self.assertFalse(self.car.update_estop(t0 + 5.1))
        self.assertAlmostEqual(self.car.approach_started, t0 + 5.0, places=6)
        speed = ccm.JUNCTION_APPROACH_SPEED
        self.assertEqual(self.car.last_request, (speed, speed, speed, speed))
        self.assertIsNotNone(self.car.boost_until)
        self.assertEqual(max(self.car.last_motor), max(ccm.START_BOOST_SPEED, speed))
        # 재출발 시 출발 보정: 요청 출력(last_request)은 그대로, 실제 출력은 보정 배율 적용

        self.car.approach_step(t0 + 5.1 + ccm.JUNCTION_APPROACH_TIME - 0.15)
        self.assertEqual(self.car.state, ccm.ST_J_APPROACH)

    def test_start_boost_from_stop_and_steer_gain_time_frozen(self) -> None:
        """
        함수이름: test_start_boost_from_stop_and_steer_gain_time_frozen
        기능: 섹터 정지 상태에서 route_exec가 출발(S)시키면 출발 보정이 걸리고,
              비상정지 동안 조향 감쇠 기준 시각(steer_gain_time)도 함께 미뤄지는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.ir = 2
        self.car.stop_all("TEST")
        self.rx.handle_payload(_path(200, 0, "S", ["N2"], ["P"]))
        route_exec.tick(self.car)
        self.assertEqual(self.car.state, ccm.ST_DRIVE)
        self.assertIsNotNone(self.car.boost_until)

        t0 = time.monotonic()
        self.car.steer_gain_time = t0
        self.safety.should_stop_motor = True
        self.assertTrue(self.car.update_estop(t0))
        self.safety.should_stop_motor = False
        self.assertFalse(self.car.update_estop(t0 + 2.0))
        self.assertAlmostEqual(self.car.steer_gain_time, t0 + 2.0, places=6)

    def test_turn_is_not_stopped(self) -> None:
        """
        함수이름: test_turn_is_not_stopped
        기능: 제자리 회전(J_TURN) 중에는 장애물이 있어도 비상정지하지 않는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.set_state(ccm.ST_J_HOLD)
        self.car.start_turn("LEFT")
        self.safety.should_stop_motor = True
        self.assertFalse(self.car.update_estop(time.monotonic()))
        self.assertFalse(self.car.estop_active)

    def test_reverse_command_releases_estop(self) -> None:
        """
        함수이름: test_reverse_command_releases_estop
        기능: 섹터 전진 중 비상정지 상태에서 관제 B(후진)를 수락하면 후진으로 전환되고,
              전방 감시에 "B"가 전달되며 비상정지가 풀리는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.car.ir = 7
        self.rx.handle_payload(_path(100, 0, "S", ["N2", "N6"], ["R", "P"]))
        route_exec.tick(self.car)
        self.car.start_follow()
        self.safety.should_stop_motor = True
        self.assertTrue(self.car.update_estop(time.monotonic()))

        self.rx.handle_payload(_path(101, 0, "B", ["N1", "N5"], ["R", "P"]))
        route_exec.tick(self.car)
        self.assertEqual(self.car.state, ccm.ST_R_DRIVE)
        self.assertEqual(self.safety.modes[-1], "B")
        self.assertFalse(self.car.update_estop(time.monotonic()))
        self.assertFalse(self.car.estop_active)
        self.assertEqual(self.rx.snapshot()["plan_id"], 101)


if __name__ == "__main__":
    unittest.main()
