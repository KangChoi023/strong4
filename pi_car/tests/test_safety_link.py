"""
모듈이름: test_safety_link.py
역할: 파이카 보드의 프로세스 분리(live_cam.py 상시 전방 감시 <-> car_control_mqtt.py 주행) 로컬 소켓 연동과
      감시 끊김 시 전진 정지(안전 우선) 규칙을 검증합니다.
주요구성:
    - TestSafetyLink (테스트클래스): 침입 전달, 끊김 시 정지, 후진 우회, 구동 방향 전달, 재접속 검증
연동모듈:
    - safety_link.py (SafetyLinkServer, RemoteSafety)
"""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import time
import unittest

PICAR_ROOT = Path(__file__).resolve().parent.parent
if str(PICAR_ROOT) not in sys.path:
    sys.path.insert(0, str(PICAR_ROOT))

from safety_link import RemoteSafety, SafetyLinkServer  # noqa: E402


def _wait_until(cond, timeout: float = 3.0) -> bool:
    """
    함수이름: _wait_until
    기능: 조건이 참이 될 때까지 최대 timeout초 기다립니다.
    인자:
        cond (Callable[[], bool]): 확인할 조건 함수
        timeout (float): 최대 대기 시간(초)
    리턴값:
        bool: 조건 충족 여부
    """
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class TestSafetyLink(unittest.TestCase):
    """
    클래스이름: TestSafetyLink
    기능: SafetyLinkServer와 RemoteSafety의 왕복 동작과 안전 규칙을 검증합니다.
    주요속성:
        없음
    """

    def test_intrusion_stale_reverse_and_reconnect(self) -> None:
        """
        함수이름: test_intrusion_stale_reverse_and_reconnect
        기능: 접속 전(끊김) 정지 -> 정상 수신 시 주행 허용 -> 침입 시 정지 -> 후진(B) 우회와 방향 전달 ->
              감시 갱신 중단 1초 후 정지 -> 감시 서버 재시작 후 재접속·방향 재전달을 차례로 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with tempfile.TemporaryDirectory() as tmp:
            addr = str(Path(tmp) / "safety.sock")
            modes = []
            server = SafetyLinkServer(on_drive_mode=modes.append, address=addr)
            server.start()
            safety = RemoteSafety(stale_timeout=0.3, address=addr)
            self.assertTrue(safety.should_stop_motor)
            safety.start()
            self.assertTrue(_wait_until(lambda: server.client_connected))
            self.assertTrue(_wait_until(lambda: modes == ["F"]))

            server.publish(False, time.time())
            self.assertTrue(_wait_until(lambda: not safety.should_stop_motor))
            server.publish(True, time.time())
            self.assertTrue(_wait_until(lambda: safety.should_stop_motor))
            self.assertEqual(safety.stop_reason, "전방 장애물")

            safety.set_drive_mode("B")
            self.assertFalse(safety.should_stop_motor)
            self.assertTrue(_wait_until(lambda: modes[-1] == "B"))

            safety.set_drive_mode("F")
            server.publish(False, time.time())
            self.assertTrue(_wait_until(lambda: not safety.should_stop_motor))
            time.sleep(0.4)
            self.assertTrue(safety.should_stop_motor)
            self.assertEqual(safety.stop_reason, "감시 끊김")

            server.stop()
            server2 = SafetyLinkServer(on_drive_mode=modes.append, address=addr)
            server2.start()
            try:
                self.assertTrue(_wait_until(lambda: server2.client_connected, 4.0))
                server2.publish(False, time.time())
                self.assertTrue(_wait_until(lambda: not safety.should_stop_motor))
                self.assertEqual(modes[-1], "F")
            finally:
                safety.close()
                server2.stop()


if __name__ == "__main__":
    unittest.main()
