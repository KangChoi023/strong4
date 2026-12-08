"""
모듈이름: visualizer.py
역할: 천장 카메라 원본 프레임 위에 평상시 개방된 노드/섹터 외곽선은 숨기고,
      침입(장애물 차단) 구역은 붉은색으로, 현재 최적 경로에 포함된 섹터는 초록색으로만 깔끔하게
      하이라이팅하여 8000번 포트 웹 라이브 스트리밍 및 주행 영상 녹화 파일(mp4)을 생성합니다.
주요구성:
    - ControlVisualizer (클래스): 침입(적색)·최적경로(녹색) 선택적 하이라이팅, MJPEG 웹 송출 및 VideoWriter 녹화 관리기
연동모듈:
    - config.py, roi_base.py, map_graph.py, path_planner.py, ring_buffer.py, state_machine.py, web_streamer.py
    - orchestrator.py / main.py (매 프레임 render_and_record 호출)
"""

from __future__ import annotations

from datetime import datetime
import logging
from pathlib import Path
from typing import Optional, Sequence, Set, Tuple

from .config import ControlConfig
from .map_graph import AGVPose, MapGraph
from .path_planner import PathPlan
from .ring_buffer import RingBufferSnapshot
from .roi_base import BBox, make_sector_id
from .state_machine import FSMState
from .web_streamer import ControlWebStreamer

logger = logging.getLogger(__name__)

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore

    _HAS_CV2 = True
except ImportError:
    cv2 = None
    np = None
    _HAS_CV2 = False


class ControlVisualizer:
    """
    클래스이름: ControlVisualizer
    기능: 개방 상태의 일반 노드/섹터 윤곽선은 화면에서 숨기고, 장애물 침입이 감지된 구역은 붉은색으로,
          현재 최적 경로에 포함된 섹터는 초록색으로만 하이라이팅하여 녹화 및 출력하는 시각화 클래스입니다.
    주요속성:
        config (ControlConfig): 해상도, FPS, 코덱, 웹 스트리밍, 화면 표시 및 녹화 설정 객체
        graph (MapGraph): ROI 다각형 좌표 및 차단 상태 조회용 맵 그래프 객체
        web_streamer (ControlWebStreamer): 8000번 포트 내장 MJPEG 웹 라이브 스트리밍 서버
        video_path (Optional[Path]): 현재 녹화 중인 출력 동영상 파일 경로
        _writer (Optional[object]): 내부 cv2.VideoWriter 인스턴스
    주요메서드:
        create_blank_frame: 카메라 미연결 시뮬레이션용 빈 배경 프레임 생성
        render_and_record: 적색(침입)/녹색(최적경로) 하이라이팅 합성, 웹 송출, 파일 기록 및 모니터 출력
        close: 웹 서버, 녹화 파일 및 윈도우 자원 해제
    """

    def __init__(
        self,
        config: ControlConfig,
        graph: MapGraph,
        output_video_path: Optional[Path] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 오버레이 시각화기, 8000번 포트 MJPEG 웹 스트리밍 서버 및 OpenCV VideoWriter를 초기화합니다.
        인자:
            config (ControlConfig): 해상도, FPS, 코덱, 웹 스트리밍, 화면 표시 및 녹화 설정 객체
            graph (MapGraph): ROI 다각형 및 차단 상태를 참조할 맵 그래프 객체
            output_video_path (Optional[Path]): 저장할 영상 파일 경로 (None이면 logs/ 아래 타임스탬프 파일 자동 생성)
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.graph = graph
        self._writer: Optional[object] = None
        self.video_path: Optional[Path] = None

        self.web_streamer = ControlWebStreamer(config)
        self.web_streamer.start()

        if not _HAS_CV2 and (
            config.display_enabled or config.record_video or config.web_stream_enabled
        ):
            logger.warning(
                "[VISUALIZER] OpenCV(cv2)가 설치되지 않아 영상 오버레이/녹화를 건너뜁니다."
            )
            return

        if _HAS_CV2 and config.record_video:
            self.start_recording(output_video_path)

    @property
    def is_recording(self) -> bool:
        """
        함수이름: is_recording
        기능: 현재 주행 녹화(VideoWriter)가 열려 있는지 반환합니다.
        인자:
            없음
        리턴값:
            bool: 녹화 중이면 True
        """
        return self._writer is not None

    def start_recording(self, output_video_path: Optional[Path] = None) -> None:
        """
        함수이름: start_recording
        기능: 주행 녹화 mp4 파일을 엽니다 (이미 녹화 중이거나 cv2가 없으면 무시).
              상시 실행되는 live_cam.py는 메인 접속 시 녹화를 시작하고 끊기면 멈춰 주행 단위로 파일을 나눕니다.
        인자:
            output_video_path (Optional[Path]): 저장 경로 (None이면 logs/agv_control_<시각>.mp4)
        리턴값:
            None: 반환값 없음
        """
        if not _HAS_CV2 or self._writer is not None:
            return
        self.config.log_dir.mkdir(parents=True, exist_ok=True)
        if output_video_path is None:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            output_video_path = self.config.log_dir / f"agv_control_{stamp}.mp4"
        self.video_path = output_video_path
        fourcc = cv2.VideoWriter_fourcc(*self.config.video_codec)
        self._writer = cv2.VideoWriter(
            str(output_video_path),
            fourcc,
            float(self.config.video_fps),
            (self.config.frame_width, self.config.frame_height),
        )
        logger.info("[VISUALIZER] 주행 녹화 시작: %s", output_video_path)

    def stop_recording(self) -> None:
        """
        함수이름: stop_recording
        기능: 열려 있는 주행 녹화 파일을 저장하고 닫습니다 (웹 송출은 계속).
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if self._writer is not None:
            self._writer.release()  # type: ignore[attr-defined]
            self._writer = None
            logger.info("[VISUALIZER] 주행 녹화 저장 완료: %s", self.video_path)

    def create_blank_frame(self) -> Optional[object]:
        """
        함수이름: create_blank_frame
        기능: 실물 카메라 영상이 없는 가상 시뮬레이션 모드에서 오버레이를 그릴 어두운 배경 캔버스를 생성합니다.
        인자:
            없음
        리턴값:
            Optional[object]: 생성된 OpenCV BGR 이미지 배열 (cv2 미설치 시 None)
        """
        if not _HAS_CV2:
            return None
        canvas = np.full(
            (self.config.frame_height, self.config.frame_width, 3),
            fill_value=24,
            dtype=np.uint8,
        )
        return canvas

    def _collect_optimal_path_rois(
        self, pose: AGVPose, planned_remaining_nodes: Sequence[str]
    ) -> Tuple[Set[str], Set[str]]:
        """
        함수이름: _collect_optimal_path_rois
        기능: 현재 차량 위치와 남은 최적 경로 노드 시퀀스로부터 초록색으로 하이라이팅할
              최적 경로 포함 섹터 ID 집합과 경유 노드 ID 집합을 추출합니다.
        인자:
            pose (AGVPose): 현재 파이카 위치 및 진입 섹터 스냅샷
            planned_remaining_nodes (Sequence[str]): 현재 최적 경로의 잔여 방문 노드 목록
        리턴값:
            Tuple[Set[str], Set[str]]: (최적 경로 포함 섹터 ID 집합, 최적 경로 경유 노드 ID 집합)
        """
        path_sectors: Set[str] = set()
        path_nodes: Set[str] = set()

        if not planned_remaining_nodes:
            return path_sectors, path_nodes

        if pose.active_sector is not None:
            path_sectors.add(pose.active_sector)

        route_nodes = [pose.curr_node, *planned_remaining_nodes]
        for i in range(len(route_nodes) - 1):
            u, v = route_nodes[i], route_nodes[i + 1]
            if v in self.graph.adjacency.get(u, []):
                path_sectors.add(make_sector_id(u, v))
                path_nodes.add(u)
                path_nodes.add(v)

        return path_sectors, path_nodes

    def render_and_record(
        self,
        frame: Optional[object],
        fsm_state: FSMState,
        pose: AGVPose,
        ring_snapshot: RingBufferSnapshot,
        active_plan: Optional[PathPlan],
        planned_remaining_nodes: Sequence[str],
        obstacle_bboxes: Sequence[BBox] = (),
        agv_bboxes: Sequence[BBox] = (),
    ) -> Optional[object]:
        """
        함수이름: render_and_record
        기능: 원본 프레임 위에 기본 개방 ROI는 숨기고, 침입(차단) 구역은 붉은색으로, 최적 경로에 포함된
              섹터(및 연결 교차점)는 초록색으로만 하이라이팅하여 녹화 파일 저장 및 선택적 화면 출력을 수행합니다.
        인자:
            frame (Optional[object]): 카메라 원본 BGR 프레임 (None이면 빈 캔버스 자동 생성)
            fsm_state (FSMState): 현재 관제 FSM 상태
            pose (AGVPose): 현재 파이카 위치 및 방향 스냅샷
            ring_snapshot (RingBufferSnapshot): 현재 링버퍼 상태 스냅샷
            active_plan (Optional[PathPlan]): 가장 최근 발행된 주행/정지 계획
            planned_remaining_nodes (Sequence[str]): 남은 목표 경로 노드 시퀀스
            obstacle_bboxes (Sequence[BBox]): 탐지된 장애물 바운딩 박스 목록
            agv_bboxes (Sequence[BBox]): 탐지된 파이카 바운딩 박스 목록
        리턴값:
            Optional[object]: 하이라이팅이 합성된 BGR 이미지 배열 (cv2 미설치 시 None)
        """
        status_payload = {
            "fsm_state": fsm_state.value,
            "curr_node": pose.curr_node,
            "active_sector": pose.active_sector,
            "heading": pose.heading,
            "ring_buffer": list(ring_snapshot.buffer),
            "planned_remaining_nodes": list(planned_remaining_nodes),
        }

        if not _HAS_CV2:
            self.web_streamer.buffer.update_status(status_payload)
            return None

        need_render = (
            bool(self.config.display_enabled)
            or (self._writer is not None)
            or self.web_streamer.should_encode_frame()
        )
        if not need_render:
            self.web_streamer.buffer.update_status(status_payload)
            return None

        if frame is None or not hasattr(frame, "copy"):
            canvas = self.create_blank_frame()
        else:
            canvas = frame.copy()  # type: ignore[attr-defined]
            if (canvas.shape[1], canvas.shape[0]) != (
                self.config.frame_width,
                self.config.frame_height,
            ):
                canvas = cv2.resize(
                    canvas, (self.config.frame_width, self.config.frame_height)
                )

        overlay = canvas.copy()
        blocked_sectors = self.graph.get_blocked_sectors(raw=True)
        blocked_nodes = self.graph.get_blocked_nodes()
        path_sectors, path_nodes = self._collect_optimal_path_rois(
            pose, planned_remaining_nodes
        )
        roi_map = self.graph.roi_map

        # 1. 섹터 하이라이팅: 침입 감지(붉은색) > 최적 경로 포함(초록색) > 그 외 개방 구역은 숨김!
        for sid, roi in roi_map.sector_rois.items():
            pts = np.array(roi.polygon, dtype=np.int32).reshape((-1, 1, 2))
            if sid in blocked_sectors:
                cv2.fillPoly(overlay, [pts], (30, 30, 235))
                cv2.polylines(canvas, [pts], True, (0, 0, 255), 2)
            elif sid in path_sectors:
                cv2.fillPoly(overlay, [pts], (60, 205, 75))
                cv2.polylines(canvas, [pts], True, (40, 235, 90), 2)
            elif self.config.show_idle_roi_wireframe:
                cv2.polylines(canvas, [pts], True, (90, 100, 115), 1)

        # 2. 정팔각형 노드 하이라이팅: 침입 감지(붉은색) > 최적 경로 경유지(초록색 이음새 연결) > 그 외 숨김!
        for nid, roi in roi_map.node_rois.items():
            pts = np.array(roi.polygon, dtype=np.int32).reshape((-1, 1, 2))
            if nid in blocked_nodes:
                cv2.fillPoly(overlay, [pts], (20, 20, 240))
                cv2.polylines(canvas, [pts], True, (0, 0, 255), 2)
            elif nid in path_nodes:
                cv2.fillPoly(overlay, [pts], (60, 205, 75))
            elif self.config.show_idle_roi_wireframe:
                cv2.polylines(canvas, [pts], True, (130, 140, 155), 1)

        # 상단 슬림 반투명 HUD 배경 (상단 0행 섹터 가림 방지를 위해 반투명 슬림 바 적용)
        cv2.rectangle(overlay, (0, 0), (self.config.frame_width, 28), (15, 23, 42), -1)

        cv2.addWeighted(overlay, 0.38, canvas, 0.62, 0, canvas)

        # QA 와이어프레임 디버그 모드가 켜진 경우에만 노드 텍스트 출력 (기본 시연 시 비표시)
        if self.config.show_idle_roi_wireframe:
            for nid, roi in roi_map.node_rois.items():
                cx, cy = roi.center
                cv2.putText(
                    canvas,
                    nid,
                    (int(cx) - 14, int(cy) + 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (240, 245, 250),
                    1,
                    cv2.LINE_AA,
                )

        # 추론 바운딩 박스 표시 (장애물: 적색, 파이카: 하늘색)
        for x1, y1, x2, y2 in obstacle_bboxes:
            cv2.rectangle(canvas, (int(x1), int(y1)), (int(x2), int(y2)), (0, 60, 255), 2)
        for x1, y1, x2, y2 in agv_bboxes:
            cv2.rectangle(canvas, (int(x1), int(y1)), (int(x2), int(y2)), (255, 220, 0), 2)

        # 상단 슬림 상태 HUD 텍스트
        hud_text = (
            f"FSM: {fsm_state.value} | Node: {pose.curr_node}"
            f" ({pose.active_sector or 'AT_NODE'}) | Heading: {pose.heading}"
            f" | RingBuf: {list(ring_snapshot.buffer)}"
        )
        cv2.putText(
            canvas,
            hud_text,
            (10, 19),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (245, 250, 255),
            1,
            cv2.LINE_AA,
        )

        self.web_streamer.push_bgr_frame(canvas, status_payload=status_payload)

        if self._writer is not None:
            self._writer.write(canvas)  # type: ignore[attr-defined]

        if self.config.display_enabled:
            cv2.imshow("AGV Control Monitor", canvas)
            cv2.waitKey(1)

        return canvas

    def close(self) -> None:
        """
        함수이름: close
        기능: 내장 MJPEG 웹 스트리밍 서버, VideoWriter 스트림 및 OpenCV 디버그 윈도우 자원을 안전하게 해제합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.web_streamer.stop()
        self.stop_recording()
        if _HAS_CV2 and self.config.display_enabled:
            cv2.destroyAllWindows()
