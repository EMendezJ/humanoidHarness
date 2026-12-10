"""Fake G1 over DDS: run the real-robot code path (robot_real.py, check_real.py, agent.py --backend real)
without the robot.

Wraps robot_sim.SimRobot (same scene, Revo2 hands, objects and head camera) and speaks what the G1 and its
Jetson speak: rt/lowstate out, rt/lowcmd in, rt/brainco/{left,right}/{cmd,state}, and cam_server.py's ZMQ
reply to b"get" (meta json, color JPEG, depth uint16 PNG in mm).

    python fake_g1.py --scene lata_caja [--viewer]
    HH_DOMAIN=1 python check_real.py status --iface lo
    HH_DOMAIN=1 python agent.py --backend real --iface lo --cam-host 127.0.0.1 --arms left

It uses DDS domain 1 on lo (like unitree_mujoco), so it never reaches a real robot, and a client left on
domain 0 finds nothing. Like SimRobot it is kinematic: the arms follow rt/lowcmd's q exactly (kp/kd are
ignored) and a hand closing next to an object welds it. It tests the deploy code (DDS, publisher rate
limit, hand topics, camera client, confirmations), not the gains or the grasp physics.
Sim-only extra on the camera port: b"objects" -> JSON {name: [x, y, z]} relative to the pelvis.
"""
import argparse
import json
import threading
import time
import cv2
import numpy as np
import zmq

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_, unitree_go_msg_dds__MotorState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_

from kinematics import G1Kinematics
from robot_real import ARM_IDS
from robot_sim import SimRobot, SCENES, FURNITURE_SCENES

MODE_MACHINE = 5      # our G1 Edu U7 (see the team manual)
DT = 0.004            # sim step and rt/lowstate period: 250 Hz, the rate RealRobot publishes rt/lowcmd at
SIDES = ("left", "right")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="lata_caja", choices=list(SCENES) + list(FURNITURE_SCENES))
    ap.add_argument("--domain", type=int, default=1, help="dominio DDS (1 = simulación; 0 es el robot real)")
    ap.add_argument("--iface", default="lo")
    ap.add_argument("--cam-port", type=int, default=55600)
    ap.add_argument("--viewer", action="store_true", help="visor MuJoCo")
    a = ap.parse_args()
    if a.domain == 0:
        ap.error("el dominio 0 es el del robot real: usa otro (por defecto 1)")

    ChannelFactoryInitialize(a.domain, a.iface)
    # Two publishers of rt/lowstate on one domain (e.g. a fake left running) mix their states without any
    # error: clients then read arms and hands that jump between both. Refuse to start in that case.
    seen = []
    ChannelSubscriber("rt/lowstate", LowState_).Init(lambda m: seen.append(1), 10)
    time.sleep(1.0)
    if seen:
        raise SystemExit(f"ya hay otro proceso publicando rt/lowstate en el dominio {a.domain} "
                         f"(¿otro fake_g1.py?): detenlo antes de arrancar este")
    # Arms down like the real robot at start-up: RealRobot holds that pose until the motion primitives move it.
    sim = SimRobot(G1Kinematics(), realtime=True, viewer=a.viewer, scene=a.scene, start_ready=False)

    # DDS callbacks run on their own threads: they only store the latest command, the loop applies it.
    lock = threading.Lock()
    pending = dict(arm=None, left=None, right=None)

    def on_lowcmd(msg):
        q = np.array([msg.motor_cmd[i].q for i in ARM_IDS])
        with lock:
            pending["arm"] = q

    def on_hand(side, msg):
        q = np.array([msg.cmds[i].q for i in range(6)])
        with lock:
            pending[side] = q

    ChannelSubscriber("rt/lowcmd", LowCmd_).Init(on_lowcmd, 10)
    low_pub = ChannelPublisher("rt/lowstate", LowState_)
    low_pub.Init()
    hand_pub = {}
    for side in SIDES:
        ChannelSubscriber(f"rt/brainco/{side}/cmd", MotorCmds_).Init(lambda m, s=side: on_hand(s, m), 10)
        hand_pub[side] = ChannelPublisher(f"rt/brainco/{side}/state", MotorStates_)
        hand_pub[side].Init()

    state = unitree_hg_msg_dds__LowState_()
    state.mode_machine = MODE_MACHINE
    hand_msg = {s: MotorStates_(states=[unitree_go_msg_dds__MotorState_() for _ in range(6)]) for s in SIDES}

    sock = zmq.Context.instance().socket(zmq.REP)
    sock.bind(f"tcp://127.0.0.1:{a.cam_port}")
    K = sim.K
    meta = dict(w=640, h=480, fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2], source="fake_g1")
    print(f"fake G1 '{a.scene}': DDS dominio {a.domain} en {a.iface}, cámara en tcp://127.0.0.1:{a.cam_port}",
          flush=True)

    try:
        while True:
            with lock:
                arm, hands = pending["arm"], {s: pending[s] for s in SIDES}
                pending.update(arm=None, left=None, right=None)
            if arm is not None:
                sim.command_arm(arm)
            for side, q in hands.items():
                if q is not None:
                    sim.set_hand(side, q)
            sim.sleep(DT)

            for k, q in zip(ARM_IDS, sim.arm_q()):      # every other body joint stays at 0 in the sim
                state.motor_state[k].q = float(q)
            low_pub.Write(state)
            for side in SIDES:
                for i, q in enumerate(sim.hand_state(side)):
                    hand_msg[side].states[i].q = float(q)
                hand_pub[side].Write(hand_msg[side])

            # The renderer belongs to this thread, so the camera is served here, between sim steps.
            try:
                req = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                continue
            if req == b"objects":
                sock.send(json.dumps({n: np.round(p, 4).tolist() for n, p in sim.object_positions().items()}).encode())
                continue
            rgb, depth, _ = sim.rgbd()
            jpg = cv2.imencode(".jpg", rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
            png = cv2.imencode(".png", (depth * 1000).astype(np.uint16))[1].tobytes()
            sock.send_multipart([json.dumps(dict(meta, t=time.time())).encode(), jpg, png])
    except KeyboardInterrupt:
        pass
    finally:
        sim.close()


if __name__ == "__main__":
    main()
