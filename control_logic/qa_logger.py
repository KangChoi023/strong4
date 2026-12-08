"""
모듈이름: qa_logger.py
역할: 온디바이스 헤드리스 운용 및 QA 사후 분석을 위해 콘솔과 타임스탬프 파일 로그를 동시에 기록하도록 설정합니다.
주요구성:
    - setup_qa_logging (함수): 로그 디렉터리 생성 및 파일/스트림 핸들러 포맷 초기화 함수
연동모듈:
    - main.py, demo_simulator.py (관제 시작 시 로거 초기화 호출)
"""

from __future__ import annotations

from datetime import datetime
import logging
from pathlib import Path


def setup_qa_logging(log_dir: Path, level: int = logging.INFO) -> Path:
    """
    함수이름: setup_qa_logging
    기능: QA 추적성을 위해 콘솔 출력과 타임스탬프 파일 로그 핸들러를 동시에 초기화합니다.
    인자:
        log_dir (Path): 로그 파일을 저장할 디렉터리 경로
        level (int): 로깅 레벨 상수 (기본값: logging.INFO)
    리턴값:
        Path: 생성된 타임스탬프 로그 파일의 전체 경로
    """
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_file = log_dir / f"agv_control_{stamp}.log"

    formatter = logging.Formatter(
        fmt="%(asctime)s.%(msecs)03d [%(levelname)s] %(name)s: %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )

    root_logger = logging.getLogger("control_logic")
    root_logger.setLevel(level)
    root_logger.handlers.clear()

    file_handler = logging.FileHandler(log_file, encoding="utf-8")
    file_handler.setFormatter(formatter)
    root_logger.addHandler(file_handler)

    console_handler = logging.StreamHandler()
    console_handler.setFormatter(formatter)
    root_logger.addHandler(console_handler)

    root_logger.info("QA 로그 기록 시작: %s", log_file)
    return log_file
