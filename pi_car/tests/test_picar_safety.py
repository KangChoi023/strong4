"""
모듈이름: test_picar_safety.py
역할: 파이카(AGV) 온보드 1인칭 전방 안전 감시 모듈(사다리꼴 B방식 중첩 판정, 적치박스 비간섭, ONNX 디코딩,
      STOP/MOVING 디바운싱, 후진 'B' 데드락 방지 우회) 및 전체 한글 주석 컨벤션 준수 여부를 자동 검증합니다.
주요구성:
    - TestTrapezoidROIZone (테스트클래스): 파이카뷰 실측 기반 사다리꼴 생성 및 B방식 완전 교차·비간섭 검증
    - TestONNXDecodeAndPipeline (테스트클래스): 640x480 Letterbox 좌표 복원, 클래스 필터링 및 메인 루프 검증
    - TestSafetyControllerCallbacksAndReverseBypass (테스트클래스): STOP/MOVING 일원화, 디바운싱, 후진 우회 검증
    - TestPiCarDocstringConvention (테스트클래스): PI car 하위 모든 파이썬 파일의 모듈/클래스/함수 주석 AST 검사
연동모듈:
    - picar_safety 패키지 하위 전체 모듈
"""

from __future__ import annotations

import ast
import http.client
import json
from pathlib import Path
import sys
import unittest

# PI car 폴더 내부 단독 실행 및 상위 폴더 실행 모두 지원
PICAR_ROOT = Path(__file__).resolve().parent.parent
if str(PICAR_ROOT) not in sys.path:
    sys.path.insert(0, str(PICAR_ROOT))

from picar_safety.config import PiCarSafetyConfig  # noqa: E402
from picar_safety.display_ui import PiCarDisplayUI  # noqa: E402
from picar_safety.main import run_safety_pipeline  # noqa: E402
from picar_safety.onnx_detector import (  # noqa: E402
    compute_letterbox_meta,
    decode_yolo_detections,
    parse_onnx_names_metadata,
    resolve_target_class_ids,
)
from picar_safety.roi_zone import (  # noqa: E402
    DetectedObject,
    TrapezoidSafetyROI,
)
from picar_safety.safety_controller import (  # noqa: E402
    SafetyController,
    SafetyStatus,
)


class TestTrapezoidROIZone(unittest.TestCase):
    """
    클래스이름: TestTrapezoidROIZone
    기능: 파이카뷰(640x480) 실측 사다리꼴 ROI가 좌측 3단 적치 구역 박스와 우측 배경 소화기에는 반응하지 않으면서,
          차체 폭 여유 구간 내 장애물(꼭짓점 포함 및 가로지르는 박스 모두)을 B방식으로 정확히 잡아내는지 검증합니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_storage_boxes_ignored_and_lane_obstacles_caught_mode_b(self) -> None:
        """
        함수이름: test_storage_boxes_ignored_and_lane_obstacles_caught_mode_b
        기능: 640x480 기준 좌측 적치 박스 및 우측 소화기는 False, 주행 라인 및 차체 폭 여유 내 사람·박스·가로막대
              바운딩 박스는 B방식(BBOX_OVERLAP)에서 모두 True로 판정되는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = PiCarSafetyConfig()
        roi = TrapezoidSafetyROI(cfg)
        self.assertEqual(
            roi.polygon,
            ((147.0, 400.0), (463.0, 400.0), (504.0, 476.0), (104.0, 476.0)),
        )

        # 1) 파이카뷰 좌측 3단 갈색 적치 구역 박스 (x=0..125, y=118..313) -> 감시 영역 밖!
        self.assertFalse(roi.check_bbox((0.0, 118.0, 125.0, 313.0)))
        # 2) 우측 배경 소화기 (x=492..558, y=188..286) 및 우측 끝 박스 -> 감시 영역 밖!
        self.assertFalse(roi.check_bbox((492.0, 188.0, 558.0, 286.0)))
        self.assertFalse(roi.check_bbox((595.0, 170.0, 640.0, 294.0)))
        # 2-B) 2/3 축소에 따라 아직 먼 교차로 건너편 객체(y2=350 < 400)는 미리 반응하지 않음!
        self.assertFalse(roi.check_bbox((265.0, 140.0, 345.0, 350.0)))
        # 2-C) [2026-12-07 재축소] 이전 감시 구간(y=362~400)에만 걸치는 객체도 이제 반응하지 않음
        self.assertFalse(roi.check_bbox((265.0, 140.0, 345.0, 390.0)))

        # 3) 근거리 감시 구간(y>=400)에 진입한 사람(상반신은 위로 뻗고 하반신이 사다리꼴 진입) -> 침입 True!
        self.assertTrue(roi.check_bbox((265.0, 140.0, 345.0, 410.0)))
        # 4) 검은 라인 바깥이지만 파이카 좌측 바퀴 폭 여유 구간에 놓인 박스 -> 침입 True!
        self.assertTrue(roi.check_bbox((145.0, 380.0, 210.0, 450.0)))
        # 5) 꼭짓점은 모두 사다리꼴 바깥에 있으나 사다리꼴을 좌우로 관통하는 긴 장애물 -> 선분 교차로 침입 True!
        self.assertTrue(roi.check_bbox((40.0, 390.0, 600.0, 420.0)))


class TestONNXDecodeAndPipeline(unittest.TestCase):
    """
    클래스이름: TestONNXDecodeAndPipeline
    기능: PI car 폴더의 1인칭 ONNX 가중치 존재 여부, 640x480 -> 320x320 Letterbox 좌표 역변환,
          대상 클래스(human, box, forklift) 필터링 및 4단계 메인 파이프라인 구동을 검증합니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_onnx_weight_exists_and_640x480_decode_works(self) -> None:
        """
        함수이름: test_onnx_weight_exists_and_640x480_decode_works
        기능: onnx_int8_static_nodecode.onnx 파일 존재를 확인하고, 640x480 기준 Letterbox(scale=0.5, 상하 패딩 40px)
              역변환 및 중복 박스 NMS, 비대상 클래스(pallet) 제외가 정상 수행되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = PiCarSafetyConfig()
        self.assertTrue(cfg.onnx_model_path.exists())

        cmap = parse_onnx_names_metadata(
            "{0: 'human', 1: 'box', 2: 'pallet', 3: 'forklift', 4: 'obstacle'}",
            cfg.onnx_class_names,
        )
        tids = resolve_target_class_ids(cmap, cfg.stop_target_classes)
        self.assertEqual(tids, {0, 1, 3})

        meta = compute_letterbox_meta(640, 480, 320, 320)
        self.assertAlmostEqual(meta.scale, 0.5)
        self.assertEqual((meta.new_w, meta.new_h), (320, 240))
        self.assertEqual((meta.pad_top, meta.pad_bottom), (40, 40))

        # 640x480 전방 중앙(cx=300, cy=360, w=80, h=120 -> [260, 300, 340, 420])의 human:
        # 320x320 공간에서는 cx=150, cy=360*0.5+40=220, w=40, h=60
        anchors = [
            [150.0, 220.0, 40.0, 60.0, 0.92, 0.01, 0.01, 0.01, 0.01],  # human (유지)
            [151.0, 221.0, 40.0, 60.0, 0.65, 0.01, 0.01, 0.01, 0.01],  # 중복 human (NMS 제거)
            [150.0, 220.0, 40.0, 60.0, 0.01, 0.01, 0.96, 0.01, 0.01],  # pallet (대상 아님 제외)
        ]
        raw_1x9xn = [[[anchors[a][ch] for a in range(len(anchors))] for ch in range(9)]]

        dets = decode_yolo_detections(
            raw_output=raw_1x9xn,
            meta=meta,
            conf_threshold=0.40,
            iou_threshold=0.45,
            target_class_ids=tids,
            class_names_map=cmap,
        )
        self.assertEqual(len(dets), 1)
        self.assertEqual(dets[0].class_name, "human")
        self.assertEqual(dets[0].bbox, (260.0, 300.0, 340.0, 420.0))

    def test_run_safety_pipeline_with_mock_grabber_and_detector(self) -> None:
        """
        함수이름: test_run_safety_pipeline_with_mock_grabber_and_detector
        기능: 가상 카메라 캡처기와 추론기를 연결해 run_safety_pipeline을 구동했을 때,
              전방 침입 시 STOP 전환 콜백이 정상 호출되고 종료 시 카메라 close()가 수행되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """

        class MockGrabber:
            """
            클래스이름: MockGrabber
            기능: 2개의 더미 프레임을 순차 반환한 뒤 종료하는 테스트용 카메라 캡처기입니다.
            주요속성:
                count (int): 남은 프레임 수
                closed (bool): close() 호출 여부
            """

            def __init__(self) -> None:
                """
                함수이름: __init__
                기능: 프레임 카운트(2)와 종료 플래그를 초기화합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.count = 2
                self.closed = False

            def read_frame(self) -> object | None:
                """
                함수이름: read_frame
                기능: 카운트가 남아 있으면 더미 프레임 문자열을 반환하고 소진 시 None을 반환합니다.
                인자:
                    없음
                리턴값:
                    object | None: 더미 프레임 또는 None
                """
                if self.count <= 0:
                    return None
                self.count -= 1
                return "DUMMY_640x480_FRAME"

            def close(self) -> None:
                """
                함수이름: close
                기능: 캡처기 종료 상태를 기록합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.closed = True

        class MockDetector:
            """
            클래스이름: MockDetector
            기능: 전방 감시 영역 한가운데의 박스 객체 1개를 반환하는 테스트용 추론기입니다.
            주요속성:
                calls (int): detect 호출 횟수
            """

            def __init__(self) -> None:
                """
                함수이름: __init__
                기능: 호출 횟수 카운터를 0으로 초기화합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.calls = 0

            def detect(self, bgr_frame: object) -> list[DetectedObject]:
                """
                함수이름: detect
                기능: 호출 횟수를 증가시키고 감시 사다리꼴 내부의 box 객체를 반환합니다.
                인자:
                    bgr_frame (object): 입력 프레임 객체
                리턴값:
                    list[DetectedObject]: 테스트용 탐지 객체 리스트
                """
                self.calls += 1
                return [
                    DetectedObject(
                        bbox=(270.0, 350.0, 340.0, 430.0),
                        class_id=1,
                        class_name="box",
                        confidence=0.89,
                    )
                ]

        stop_events: list[str] = []

        def on_stop_cb(st: SafetyStatus) -> None:
            """
            함수이름: on_stop_cb
            기능: 정지 콜백 호출 시 상태 문자열을 이벤트 리스트에 기록합니다.
            인자:
                st (SafetyStatus): 전달된 안전 판정 상태 객체
            리턴값:
                None: 반환값 없음
            """
            stop_events.append(st.car_state)

        cfg = PiCarSafetyConfig(
            async_inference=False,
            web_stream_enabled=False,
            display_enabled=False,
            record_video=False,
            intrusion_on_frames=2,
        )
        grabber = MockGrabber()
        detector = MockDetector()
        ctrl = run_safety_pipeline(
            config=cfg,
            grabber=grabber,  # type: ignore[arg-type]
            detector=detector,  # type: ignore[arg-type]
            on_stop=on_stop_cb,
        )

        self.assertTrue(grabber.closed)
        self.assertEqual(detector.calls, 2)
        self.assertEqual(stop_events, ["STOP"])
        self.assertEqual(ctrl.reported_car_state, "STOP")
        self.assertTrue(ctrl.should_stop_motor)


class TestSafetyControllerCallbacksAndReverseBypass(unittest.TestCase):
    """
    클래스이름: TestSafetyControllerCallbacksAndReverseBypass
    기능: 별도의 EMERGENCY_STOP 없이 "STOP"/"MOVING" 일원화 상태가 정확히 전이되는지와,
          관제 후진("B") 명령 수신 시 전방 장애물 데드락 없이 즉시 정지 락이 우회되는지 검증합니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_stop_clear_debounce_and_reverse_deadlock_bypass(self) -> None:
        """
        함수이름: test_stop_clear_debounce_and_reverse_deadlock_bypass
        기능: 2프레임 연속 침입 시 STOP 발동 -> 후진('B') 전환 시 즉시 MOVING 우회 ->
              다시 전진('F') 복귀 및 3프레임 연속 미감지 시 클리어 전환 과정을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        events: list[str] = []

        def handle_stop(st: SafetyStatus) -> None:
            """
            함수이름: handle_stop
            기능: 정지 전환 이벤트를 기록합니다.
            인자:
                st (SafetyStatus): 안전 상태 스냅샷
            리턴값:
                None: 반환값 없음
            """
            events.append(f"ON_STOP:{st.car_state}")

        def handle_clear(st: SafetyStatus) -> None:
            """
            함수이름: handle_clear
            기능: 해제 전환 이벤트를 기록합니다.
            인자:
                st (SafetyStatus): 안전 상태 스냅샷
            리턴값:
                None: 반환값 없음
            """
            events.append(f"ON_CLEAR:{st.car_state}")

        cfg = PiCarSafetyConfig(intrusion_on_frames=2, intrusion_off_frames=3)
        ctrl = SafetyController(cfg, on_stop=handle_stop, on_clear=handle_clear)
        obs = [DetectedObject((280.0, 340.0, 340.0, 430.0), 0, "human", 0.91)]

        # 1프레임째: 아직 디바운싱 전이므로 MOVING 유지
        s1 = ctrl.update(obs, timestamp=1.0)
        self.assertEqual(s1.car_state, "MOVING")
        self.assertFalse(ctrl.should_stop_motor)

        # 2프레임째: 디바운싱 달성 -> STOP 전환 및 on_stop 1회 호출!
        s2 = ctrl.update(obs, timestamp=1.1)
        self.assertEqual(s2.car_state, "STOP")
        self.assertTrue(ctrl.should_stop_motor)
        self.assertEqual(events, ["ON_STOP:STOP"])

        # 관제 링버퍼가 STOP으로 포화되어 파이카가 후진 명령('B')을 수신한 상황!
        # 전방에 여전히 장애물이 있어도 즉시 정지 락이 풀리고 후진 주행(MOVING)이 허용되어야 함!
        ctrl.set_drive_mode("B")
        self.assertFalse(ctrl.should_stop_motor)
        self.assertEqual(ctrl.reported_car_state, "MOVING")
        self.assertEqual(events, ["ON_STOP:STOP", "ON_CLEAR:MOVING"])

        s_rev = ctrl.update(obs, timestamp=1.2)
        self.assertTrue(s_rev.reverse_bypassed)
        self.assertFalse(s_rev.should_stop_motor)
        self.assertEqual(s_rev.car_state, "MOVING")

        # 후진 완료 후 교차로 회전하여 새 전진 섹터('S') 진입 & 전방 장애물 사라짐
        ctrl.set_drive_mode("S")
        for t in (1.3, 1.4, 1.5):
            s_clr = ctrl.update([], timestamp=t)
        self.assertFalse(s_clr.debounced_intrusion)
        self.assertEqual(ctrl.reported_car_state, "MOVING")


class TestWebStreamerIntegration(unittest.TestCase):
    """
    클래스이름: TestWebStreamerIntegration
    기능: live_cam.py 호환 내장 웹 서버(PiCarWebStreamer)가 PiCarDisplayUI와 통합되어
          /, /index.html, /status, /stream.mjpg 엔드포인트로 오버레이 JPEG 프레임을 정상 송출하는지 검증합니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_live_mjpeg_stream_and_status_endpoints(self) -> None:
        """
        함수이름: test_live_mjpeg_stream_and_status_endpoints
        기능: 임시 로컬 포트로 PiCarDisplayUI를 구동한 뒤 1프레임 오버레이를 렌더링하고,
              HTTP 클라이언트로 리다이렉트(/), 뷰어 페이지(/index.html), 상태 JSON(/status),
              MJPEG 멀티파트 스트림(/stream.mjpg) 첫 JPEG 프레임을 수신해 정합성을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = PiCarSafetyConfig(
            web_stream_enabled=True,
            web_stream_host="127.0.0.1",
            web_stream_port=0,
            display_enabled=False,
            record_video=False,
            intrusion_on_frames=1,
        )
        roi = TrapezoidSafetyROI(cfg)
        ctrl = SafetyController(cfg, roi=roi)
        ui = PiCarDisplayUI(cfg, roi=roi)

        try:
            self.assertTrue(ui.web_streamer.is_running)
            port = ui.web_streamer.bound_port
            self.assertGreater(port, 0)

            obs = [DetectedObject((275.0, 330.0, 345.0, 430.0), 0, "human", 0.94)]
            st = ctrl.update(obs, timestamp=10.0)
            ui.render(frame=None, status=st)

            # cv2 미설치 환경에서도 스트림 프로토콜을 검증할 수 있도록 최소 JPEG 시드 보장
            if ui.web_streamer.buffer.frame_jpeg is None:
                ui.web_streamer.push_jpeg_bytes(b"\xff\xd8\xff\xd9")

            # 1) GET / -> 301 /index.html
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
            conn.request("GET", "/")
            r_root = conn.getresponse()
            self.assertEqual(r_root.status, 301)
            self.assertEqual(r_root.getheader("Location"), "/index.html")
            r_root.read()

            # 2) GET /index.html -> stream.mjpg 포함 HTML
            conn.request("GET", "/index.html")
            r_idx = conn.getresponse()
            self.assertEqual(r_idx.status, 200)
            html_body = r_idx.read().decode("utf-8")
            self.assertIn("stream.mjpg", html_body)

            # 3) GET /status -> 최신 STOP 상태 JSON 확인
            conn.request("GET", "/status")
            r_st = conn.getresponse()
            self.assertEqual(r_st.status, 200)
            st_json = json.loads(r_st.read().decode("utf-8"))
            self.assertEqual(st_json["car_state"], "STOP")
            self.assertTrue(st_json["should_stop_motor"])
            self.assertEqual(st_json["intruding_count"], 1)
            conn.close()

            # 4) GET /stream.mjpg -> 멀티파트 MJPEG 첫 프레임 헤더 및 JPEG 매직 바이트(FFD8..FFD9) 확인
            stream_conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
            stream_conn.request("GET", "/stream.mjpg")
            r_mjpg = stream_conn.getresponse()
            self.assertEqual(r_mjpg.status, 200)
            ctype = r_mjpg.getheader("Content-Type") or ""
            self.assertIn("multipart/x-mixed-replace", ctype)

            boundary_line = r_mjpg.fp.readline()
            self.assertEqual(boundary_line, b"--FRAME\r\n")
            part_ctype = r_mjpg.fp.readline().decode("ascii")
            part_clen = r_mjpg.fp.readline().decode("ascii")
            blank = r_mjpg.fp.readline()
            self.assertIn("image/jpeg", part_ctype)
            self.assertTrue(part_clen.lower().startswith("content-length:"))
            self.assertEqual(blank, b"\r\n")

            jpg_len = int(part_clen.split(":", 1)[1].strip())
            jpg_bytes = r_mjpg.fp.read(jpg_len)
            self.assertEqual(len(jpg_bytes), jpg_len)
            self.assertTrue(jpg_bytes.startswith(b"\xff\xd8"))
            self.assertTrue(jpg_bytes.endswith(b"\xff\xd9"))
            stream_conn.close()
        finally:
            ui.close()
            self.assertFalse(ui.web_streamer.is_running)


class TestPiCarDocstringConvention(unittest.TestCase):
    """
    클래스이름: TestPiCarDocstringConvention
    기능: PI car 폴더 내 모든 파이썬 파일(picar_safety 및 tests)이 프로젝트 공통 4단 한글 주석 컨벤션
          (모듈/클래스/함수 필수 항목)을 완벽히 준수하는지 AST로 전수 검사하는 테스트 클래스입니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_all_picar_files_follow_docstring_convention(self) -> None:
        """
        함수이름: test_all_picar_files_follow_docstring_convention
        기능: picar_safety 및 tests 하위 모든 .py 파일을 파싱하여 모듈이름/역할/주요구성,
              클래스이름/기능/주요속성, 함수이름/기능/인자/리턴값의 존재와 이름 일치를 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        py_files = list((PICAR_ROOT / "picar_safety").glob("*.py")) + list(
            (PICAR_ROOT / "tests").glob("*.py")
        )
        module_keys = ("모듈이름:", "역할:", "주요구성:")
        class_keys = ("클래스이름:", "기능:", "주요속성:")
        func_keys = ("함수이름:", "기능:", "인자:", "리턴값:")

        for py_path in py_files:
            tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
            mod_doc = ast.get_docstring(tree) or ""
            for key in module_keys:
                self.assertIn(key, mod_doc, f"{py_path.name} 모듈에 '{key}' 누락")
            self.assertIn(f"모듈이름: {py_path.name}", mod_doc)

            for node in ast.walk(tree):
                if isinstance(node, ast.ClassDef):
                    cls_doc = ast.get_docstring(node) or ""
                    for key in class_keys:
                        self.assertIn(
                            key,
                            cls_doc,
                            f"{py_path.name}:{node.lineno} 클래스 '{node.name}'에 '{key}' 누락",
                        )
                    self.assertIn(f"클래스이름: {node.name}", cls_doc)
                elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    fn_doc = ast.get_docstring(node) or ""
                    for key in func_keys:
                        self.assertIn(
                            key,
                            fn_doc,
                            f"{py_path.name}:{node.lineno} 함수 '{node.name}'에 '{key}' 누락",
                        )
                    self.assertIn(f"함수이름: {node.name}", fn_doc)


if __name__ == "__main__":
    unittest.main()
