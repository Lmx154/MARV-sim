#!/usr/bin/env python3
"""Moves the Gazebo MARV model with the pose a live sim sends over UDP.

Each datagram is one ASCII line: "n e d qw qx qy qz" (NED position in metres from the start point, body FRD to NED
attitude quaternion). Gazebo's world is ENU with FLU bodies, so the bridge converts and calls the world's set_pose service.
"""

import argparse
import os
import socket
import sys
import time


def quiet_import():
    saved = os.dup(2)
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 2)
    try:
        from gz.transport13 import Node
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.boolean_pb2 import Boolean
    finally:
        os.dup2(saved, 2)
        os.close(devnull)
        os.close(saved)
    return Node, Pose, Boolean


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


H = 0.5 ** 0.5
NED_TO_ENU = (0.0, H, H, 0.0)
FLU_TO_FRD = (0.0, 1.0, 0.0, 0.0)


def to_gazebo(n, e, d, q_ned_frd):
    q = qmul(qmul(NED_TO_ENU, q_ned_frd), FLU_TO_FRD)
    return (e, n, -d), q


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=14660)
    ap.add_argument("--world", default="marv_world")
    ap.add_argument("--model", default="marv")
    ap.add_argument("--h-rest", type=float, default=0.03343273317428403)
    ap.add_argument("--hz", type=float, default=60.0)
    args = ap.parse_args()

    Node, Pose, Boolean = quiet_import()
    node = Node()
    service = f"/world/{args.world}/set_pose"
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    sock.setblocking(False)
    print(f"pose bridge: udp 127.0.0.1:{args.port} -> {service} ({args.model})", flush=True)

    period = 1.0 / args.hz
    latest = None
    sent = 0
    last_report = time.monotonic()
    while True:
        while True:
            try:
                latest = sock.recv(256)
            except BlockingIOError:
                break
        if latest is not None:
            try:
                n, e, d, qw, qx, qy, qz = (float(v) for v in latest.split())
            except ValueError:
                latest = None
                continue
            (x, y, z), (w, i, j, k) = to_gazebo(n, e, d, (qw, qx, qy, qz))
            req = Pose()
            req.name = args.model
            req.position.x, req.position.y, req.position.z = x, y, z + args.h_rest
            req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = w, i, j, k
            ok, _ = node.request(service, req, Pose, Boolean, 200)
            if ok:
                sent += 1
            latest = None
        now = time.monotonic()
        if now - last_report > 5.0:
            print(f"pose bridge: {sent / (now - last_report):.0f} poses/s", flush=True)
            sent = 0
            last_report = now
        time.sleep(period)


if __name__ == "__main__":
    sys.exit(main())
