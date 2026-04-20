

"""
- grip_open(): 그리퍼 열기
- grip_close(): 그리퍼 닫기
- grip_init_open(): 노드 시작 시 안전 상태(OPEN)
"""



def grip_open(dr, do1=1, do2=2, wait_sec=1.0):
    # Gripper OPEN: DO1=OFF, DO2=ON
    dr.set_digital_output(do1, dr.OFF)
    dr.set_digital_output(do2, dr.ON)
    dr.wait(wait_sec)


def grip_close(dr, do1=1, do2=2, wait_sec=1.0):
    # Gripper CLOSE: DO1=ON, DO2=OFF
    dr.set_digital_output(do1, dr.ON)
    dr.set_digital_output(do2, dr.OFF)
    dr.wait(wait_sec)


def grip_init_open(dr, do1=1, do2=2, wait_sec=0.2):
    # OPEN: DO1=OFF, DO2=ON
    
    dr.set_digital_output(do1, dr.OFF)
    dr.set_digital_output(do2, dr.ON)
    dr.wait(wait_sec)
