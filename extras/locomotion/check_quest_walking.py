#!/usr/bin/env python3
"""Quest input preview. No SDK clients, camera or robot command publishers."""
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
for directory in (ROOT, ROOT / 'teleop/televuer/src', ROOT / 'teleop/teleimager/src'):
    sys.path.insert(0, str(directory))
from televuer import TeleVuerWrapper
from teleop.robot_control.quest_locomotion import QuestWalkingGate

if __name__ == '__main__':
    viewer = TeleVuerWrapper(use_hand_tracking=False, binocular=False,
                            img_shape=(480, 640), display_mode='pass-through',
                            zmq=False, webrtc=False)
    gate = QuestWalkingGate()
    print('INPUT PREVIEW ONLY: no robot commands. Release both grips first.', flush=True)
    print('Open https://10.42.0.1:8012/?ws=wss://10.42.0.1:8012 and enter VR.', flush=True)
    try:
        last = 0
        while True:
            sample = viewer.get_tele_data()
            with viewer.tvuer.controller_event_time_shared.get_lock():
                source = viewer.tvuer.controller_event_time_shared.value
            fresh = 0 <= time.monotonic() - source < .2
            command = gate.command(sample, bool(sample.motion_data_ready) and fresh)
            if time.monotonic() - last >= .5:
                print(f'fresh={fresh} grips=({sample.left_ctrl_squeezeValue:.2f},'
                      f'{sample.right_ctrl_squeezeValue:.2f}) enabled={gate.engaged} '
                      f'preview vx,vy,yaw={tuple(round(x, 3) for x in command)}', flush=True)
                last = time.monotonic()
            time.sleep(.02)
    except KeyboardInterrupt:
        print('Input preview stopped.', flush=True)
    finally:
        viewer.close()
