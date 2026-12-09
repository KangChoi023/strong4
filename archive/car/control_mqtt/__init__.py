"""
모듈이름: control_mqtt
역할: 파이카 <-> 관제 디바이스 MQTT 통신 패키지
주요구성:
    - cmd_receiver    : 관제 명령 수신·파싱, 교차로에서 (노드, 행동) 하나씩 빼기
    - status_reporter : 상태(state, passed_node, node_seq)를 관제로 보고
연동모듈: car/car.py 에서 `from control_mqtt import cmd_receiver, status_reporter`
"""
