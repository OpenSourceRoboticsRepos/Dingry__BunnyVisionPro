#!/usr/bin/env python3
"""Fake Apple Vision Pro "Tracking Streamer" gRPC server (replication helper, not upstream code).

Replays examples/retargeting/data/offline_avp_stream.pkl over the same gRPC protocol as the
Tracking Streamer app (avp_stream 1.0: handtracking.HandTrackingService/StreamHandUpdates on port
12345), so the unmodified bunny_teleop_server detector node can connect to it instead of a headset.

The pickle was recorded with avp_stream.VisionProStreamer, which stored
    wrist = YUP2ZUP @ raw_wrist,  fingers = raw_fingers,  head = YUP2ZUP @ raw_head @ Rx(-90deg)
so the raw matrices are recovered by inverting those transforms.

The teleop server only starts after an initialization phase: 200 consecutive detections with both
hands flat (mean finger bend < 15 deg) and still (< 5 cm between frames). The 15 s recording never
holds that pose for more than ~23 frames, so a calibration phase is prepended: the flattest recorded
frame is streamed --calib-frames times at --calib-hz (what an operator does by holding still with
flat hands), then the recording is replayed with its original time stamps.
"""
import argparse
import json
import pickle
import time
from concurrent import futures

import grpc
import numpy as np
from avp_stream.grpc_msg import handtracking_pb2, handtracking_pb2_grpc

YUP2ZUP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], dtype=np.float64)
TH = np.radians(-90)
RX = np.array([[1, 0, 0, 0], [0, np.cos(TH), -np.sin(TH), 0], [0, np.sin(TH), np.cos(TH), 0], [0, 0, 0, 1]])
FINGER_INDEX = np.array([0, 1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 16, 17, 18, 19, 21, 22, 23, 24])


def mean_bend_deg(fingers):
    j = fingers[FINGER_INDEX][:, :3, 3]
    tip = j[[4, 8, 12, 16, 20]] - j[0:1]
    palm = j[[1, 5, 9, 13, 17]] - j[0:1]
    tip /= np.linalg.norm(tip, axis=1, keepdims=True)
    palm /= np.linalg.norm(palm, axis=1, keepdims=True)
    return float(np.degrees(np.mean(np.arccos(np.clip((tip * palm).sum(1), -1, 1)))))


def to_msg(m, mat):
    for r in range(4):
        for c in range(4):
            setattr(m, f"m{r}{c}", float(mat[r, c]))


def build_update(frame):
    upd = handtracking_pb2.HandUpdate()
    inv = YUP2ZUP.T
    to_msg(upd.left_hand.wristMatrix, inv @ frame["left_wrist"][0])
    to_msg(upd.right_hand.wristMatrix, inv @ frame["right_wrist"][0])
    for f in frame["left_fingers"]:
        to_msg(upd.left_hand.skeleton.jointMatrices.add(), f)
    for f in frame["right_fingers"]:
        to_msg(upd.right_hand.skeleton.jointMatrices.add(), f)
    to_msg(upd.Head, inv @ frame["head"][0] @ RX.T)
    return upd


class Replay(handtracking_pb2_grpc.HandTrackingServiceServicer):
    def __init__(self, args):
        self.args = args
        data = pickle.load(open(args.pkl, "rb"))
        bend = [max(mean_bend_deg(d["left_fingers"]), mean_bend_deg(d["right_fingers"])) for d in data]
        self.calib_index = int(np.argmin(bend))
        self.calib_bend = bend[self.calib_index]
        self.data = data
        self.updates = [build_update(d) for d in data]
        self.times = np.array([d["time"] for d in data]) - data[0]["time"]
        self.done = False
        print(f"[fake_avp] {len(data)} frames, {self.times[-1]:.2f} s; calibration frame #{self.calib_index} "
              f"(max mean finger bend {self.calib_bend:.1f} deg)", flush=True)

    def StreamHandUpdates(self, request, context):
        a = self.args
        print(f"[fake_avp] client connected: {context.peer()}; calibration {a.calib_frames} frames @ {a.calib_hz} Hz",
              flush=True)
        log = []
        for _ in range(a.calib_frames):
            if not context.is_active():
                return
            yield self.updates[self.calib_index]
            time.sleep(1.0 / a.calib_hz)
        if a.settle > 0:
            # keep holding the calibration pose while the client finishes its initialization handshake
            t_end = time.time() + a.settle
            while time.time() < t_end:
                yield self.updates[self.calib_index]
                time.sleep(1.0 / a.calib_hz)
        print("[fake_avp] calibration done, replaying the recording", flush=True)
        t0 = time.time()
        for i, upd in enumerate(self.updates):
            wait = t0 + self.times[i] - time.time()
            if wait > 0:
                time.sleep(wait)
            if not context.is_active():
                return
            log.append((i, time.time()))
            yield upd
        # hold the last frame shortly so the last commands get through, then end the stream
        t_end = time.time() + a.tail
        while time.time() < t_end and context.is_active():
            yield self.updates[-1]
            time.sleep(1.0 / a.calib_hz)
        if a.log:
            json.dump(dict(calib_index=self.calib_index, sent=log), open(a.log, "w"))
        print(f"[fake_avp] replay finished: {len(log)} frames in {time.time() - t0:.2f} s", flush=True)
        self.done = True


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pkl", default="/ws/BunnyVisionPro/examples/retargeting/data/offline_avp_stream.pkl")
    p.add_argument("--port", type=int, default=12345)
    p.add_argument("--calib-frames", type=int, default=300)
    p.add_argument("--calib-hz", type=float, default=90.0)
    p.add_argument("--settle", type=float, default=2.0)
    p.add_argument("--tail", type=float, default=1.0)
    p.add_argument("--log", default=None)
    args = p.parse_args()
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
    servicer = Replay(args)
    handtracking_pb2_grpc.add_HandTrackingServiceServicer_to_server(servicer, server)
    server.add_insecure_port(f"[::]:{args.port}")
    server.start()
    print(f"[fake_avp] listening on :{args.port}", flush=True)
    while not servicer.done:
        time.sleep(0.2)
    time.sleep(0.5)
    server.stop(0)


if __name__ == "__main__":
    main()
