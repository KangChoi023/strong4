"""
모듈이름: test_vision_link.py
역할: 관제 보드의 프로세스 분리(live_cam.py 상시 비전 감시 <-> main.py 관제 로직) 로컬 소켓 연동을 검증합니다.
주요구성:
    - _ListSource (테스트용 더미 클래스): 정해진 탐지 결과를 순서대로 내주는 VisionSource
    - TestVisionLink (테스트클래스): 탐지 결과 전달, 오버레이 상태 왕복, 메인 재접속, 녹화 on/off 검증
연동모듈:
    - control_logic.vision_link, control_logic.live_cam, control_logic.vision_interface
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if "control_logic" not in sys.modules:
    _spec = importlib.util.spec_from_file_location(
        "control_logic", _PKG_ROOT / "__init__.py", submodule_search_locations=[str(_PKG_ROOT)]
    )
    if _spec is not None and _spec.loader is not None:
        _mod = importlib.util.module_from_spec(_spec)
        sys.modules["control_logic"] = _mod
        _spec.loader.exec_module(_mod)

from control_logic.config import ControlConfig  # noqa: E402
from control_logic.live_cam import run_vision_service  # noqa: E402
from control_logic.map_graph import MapGraph  # noqa: E402
from control_logic.ring_buffer import StatusRingBuffer  # noqa: E402
from control_logic.state_machine import FSMState  # noqa: E402
from control_logic.vision_interface import VisionInferencePacket  # noqa: E402
from control_logic.vision_link import (  # noqa: E402
    RemoteVisionSource,
    VisionLinkServer,
    build_overlay_state,
    parse_overlay_state,
)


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


class _ListSource:
    """
    클래스이름: _ListSource
    기능: 같은 탐지 결과를 일정 간격으로 count번 내주는 테스트용 VisionSource입니다.
    주요속성:
        remaining (int): 남은 프레임 수
        boxes (list): 매 프레임 장애물 박스
    """

    def __init__(self, count: int, boxes: list) -> None:
        """
        함수이름: __init__
        기능: 프레임 수와 박스를 보관합니다.
        인자:
            count (int): 내줄 프레임 수
            boxes (list): 장애물 박스 목록
        리턴값:
            None: 반환값 없음
        """
        self.remaining = count
        self.boxes = boxes

    def read_inference(self):
        """
        함수이름: read_inference
        기능: 0.02초 간격으로 탐지 결과를 반환하고 다 쓰면 None을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[VisionInferencePacket]: 탐지 결과 또는 None
        """
        if self.remaining <= 0:
            return None
        self.remaining -= 1
        time.sleep(0.02)
        return VisionInferencePacket(frame=None, obstacle_bboxes=list(self.boxes), agv_bboxes=[], timestamp=time.time())


class TestVisionLink(unittest.TestCase):
    """
    클래스이름: TestVisionLink
    기능: VisionLinkServer / RemoteVisionSource / run_vision_service 연동을 검증합니다.
    주요속성:
        없음
    """

    def setUp(self) -> None:
        """
        함수이름: setUp
        기능: 임시 폴더에 소켓 경로를 정합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._tmp = tempfile.TemporaryDirectory()
        self.addr = str(Path(self._tmp.name) / "vision.sock")

    def tearDown(self) -> None:
        """
        함수이름: tearDown
        기능: 임시 폴더를 지웁니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._tmp.cleanup()

    def test_packets_and_overlay_roundtrip_with_reconnect(self) -> None:
        """
        함수이름: test_packets_and_overlay_roundtrip_with_reconnect
        기능: 감시 -> 메인 탐지 결과 전달(frame 제외), 메인 -> 감시 오버레이 상태 복원,
              메인 종료 후 새 메인이 다시 접속해 결과를 받는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        server = VisionLinkServer(address=self.addr)
        server.start()
        try:
            src = RemoteVisionSource(address=self.addr)
            self.assertTrue(_wait_until(lambda: server.main_connected))
            server.publish(VisionInferencePacket(frame=object(), obstacle_bboxes=[(1, 2, 3, 4)], agv_bboxes=[], timestamp=5.0))
            pkt = src.read_inference()
            self.assertIsNone(pkt.frame)
            self.assertEqual(list(pkt.obstacle_bboxes), [(1.0, 2.0, 3.0, 4.0)])
            self.assertEqual(pkt.timestamp, 5.0)

            cfg = ControlConfig(web_stream_enabled=False, record_video=False)
            graph = MapGraph(cfg)
            ring = StatusRingBuffer(size=5, comm_timeout=1.5).snapshot(0.0)
            src.send_overlay(build_overlay_state(FSMState.NORMAL, graph.get_pose(), ring, ["N2", "N3"]))
            self.assertTrue(_wait_until(lambda: server.latest_overlay(2.0) is not None))
            fsm, pose, ring2, planned = parse_overlay_state(server.latest_overlay(2.0))
            self.assertEqual((fsm, pose, planned), (FSMState.NORMAL, graph.get_pose(), ["N2", "N3"]))
            self.assertEqual(ring2, ring)

            src.close()
            self.assertTrue(_wait_until(lambda: not server.main_connected))
            src2 = RemoteVisionSource(address=self.addr)
            self.assertTrue(_wait_until(lambda: server.main_connected))
            server.publish(VisionInferencePacket(frame=None, obstacle_bboxes=[], agv_bboxes=[], timestamp=6.0))
            self.assertEqual(src2.read_inference().timestamp, 6.0)
            src2.close()
            self.assertIsNone(src2.read_inference())
        finally:
            server.stop()

    def test_service_keeps_running_and_records_only_while_main_connected(self) -> None:
        """
        함수이름: test_service_keeps_running_and_records_only_while_main_connected
        기능: 감시 서비스가 메인 없이도 프레임을 계속 처리하고, 메인이 상태를 보내는 동안에만 녹화가 켜지며
              메인이 끊기면 녹화 파일이 닫히는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(web_stream_enabled=False, record_video=True, display_enabled=False,
                            log_dir=Path(self._tmp.name) / "logs")
        server = VisionLinkServer(address=self.addr)
        source = _ListSource(150, [(10, 10, 40, 40)])
        th = threading.Thread(target=run_vision_service, args=(cfg, source, server), daemon=True)
        th.start()
        self.assertTrue(_wait_until(lambda: source.remaining < 140))

        main_src = RemoteVisionSource(address=self.addr)
        graph = MapGraph(cfg)
        ring = StatusRingBuffer(size=5, comm_timeout=1.5).snapshot(0.0)
        for _ in range(10):
            main_src.read_inference()
            main_src.send_overlay(build_overlay_state(FSMState.NORMAL, graph.get_pose(), ring, ["N2"]))
        logs = Path(self._tmp.name) / "logs"
        self.assertTrue(_wait_until(lambda: logs.exists() and any(logs.glob("agv_control_*.mp4"))))
        main_src.close()
        th.join(10)
        self.assertFalse(th.is_alive())
        self.assertEqual(source.remaining, 0)


if __name__ == "__main__":
    unittest.main()
