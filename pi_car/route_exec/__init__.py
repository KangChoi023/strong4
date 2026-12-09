"""
모듈이름: route_exec
역할: 관제 계획을 차가 "언제, 어떻게" 실행할지 판단하는 실행 규칙 패키지
주요구성:
    - executor : 대기 계획 수락·거부, start_cmd 실행(R1~R4), 교차로 확인 시 행동 꺼냄·중심 정지 시 실행, 보고용 상태
연동모듈:
    - control_mqtt.cmd_receiver : take_pending / accept / reject / pop_next / remaining / snapshot
    - car.py                    : 메인 루프에서 tick(car), [JUNCTION CONFIRMED] 직후 on_junction_confirmed(car),
                                  교차로 중심 정지(J_HOLD) 시 on_junction(car)
"""

from .executor import RouteExecutor, tick, on_junction_confirmed, on_junction, report_state

__all__ = ["RouteExecutor", "tick", "on_junction_confirmed", "on_junction", "report_state"]
# 추가 평가 스위치는 executor.py의 B_ONLY_WHEN_STOPPED를 직접 고칠 것
