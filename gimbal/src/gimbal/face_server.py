"""Face detection next to the camera: YuNet on frames from a local stream.

Runs on the machine the camera is plugged into (needs OpenCV with GStreamer
and the YuNet ONNX model) and is started there by faces.RemoteFaces over
SSH. With --publish NAME it also sends the frames with the faces drawn on
them back to MediaMTX as stream NAME (hardware H.264 over SRT), viewable
next to the camera's own stream, e.g. http://jetson-agx:8889/faces/. For every frame it writes one JSON line to stdout:

    {"t": <seconds since start>, "size": [w, h], "faces": [[cx, cy, w, h, score], ...]}

with face centres and sizes in pixels of the `size` image. Only detections
cross the network, never video.

Usage: python3 face_server.py MODEL [--source GST_PIPELINE] [--size 640x360] [--score 0.7] [--publish NAME]
"""

import argparse
import json
import sys
import time

import cv2

# MediaMTX on the Jetson. RTSP over TCP from localhost has the least delay (~0.25 s from servo
# command to detection, against ~0.4 s over SRT/MPEG-TS); decode on the hardware decoder.
DEFAULT_SOURCE = ("rtspsrc location=rtsp://127.0.0.1:8554/cam latency=0 protocols=tcp ! rtph264depay ! h264parse "
                  "! nvv4l2decoder disable-dpb=true enable-max-performance=true ! nvvidconv ! video/x-raw,format=BGRx,width={w},height={h} ! videoconvert "
                  "! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false")


PUBLISH = ("appsrc is-live=true do-timestamp=true format=time ! video/x-raw,format=BGR ! videoconvert "
           "! video/x-raw,format=BGRx ! nvvidconv ! video/x-raw(memory:NVMM),format=NV12 "
           "! nvv4l2h264enc bitrate=3000000 insert-sps-pps=true idrinterval=30 iframeinterval=30 maxperf-enable=true "
           "! h264parse config-interval=-1 ! mpegtsmux alignment=7 "
           "! srtsink uri=\"srt://127.0.0.1:8890?streamid=publish:{name}&pkt_size=1316\" latency=20 sync=false")


def draw(frame, faces, fps):
    """Boxes, scores and a centre crosshair on the frame (in place)."""
    h, w = frame.shape[:2]
    cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    biggest = max(faces, key=lambda f: f[2] * f[3]) if faces else None
    for f in faces:
        cx, cy, fw, fh, score = f
        colour = (0, 220, 0) if f is biggest else (0, 200, 255)
        p0, p1 = (int(cx - fw / 2), int(cy - fh / 2)), (int(cx + fw / 2), int(cy + fh / 2))
        cv2.rectangle(frame, p0, p1, colour, 2)
        cv2.putText(frame, f"{score:.2f}", (p0[0], max(12, p0[1] - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1)
    cv2.putText(frame, f"{len(faces)} face{'s' if len(faces) != 1 else ''}  {fps:.0f} fps", (8, h - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("model")
    p.add_argument("--source", default=DEFAULT_SOURCE)
    p.add_argument("--size", default="640x360")
    p.add_argument("--score", type=float, default=0.7)
    p.add_argument("--publish", help="also publish the annotated stream to MediaMTX under this name")
    a = p.parse_args()
    w, h = (int(v) for v in a.size.split("x"))
    cap = cv2.VideoCapture(a.source.format(w=w, h=h), cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        sys.exit("face_server: can't open the video source")
    det = cv2.FaceDetectorYN.create(a.model, "", (w, h), a.score, 0.3, 20)
    out = None
    if a.publish:
        out = cv2.VideoWriter(PUBLISH.format(name=a.publish), cv2.CAP_GSTREAMER, 0, 30, (w, h))
        if not out.isOpened():
            sys.stderr.write(f"face_server: can't publish {a.publish}; detecting without it\n")
            out = None
    t0 = last = time.time()
    fps = 0.0
    sys.stderr.write("ready\n"); sys.stderr.flush()
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("face_server: the video source stopped")
        if frame.shape[1] != w or frame.shape[0] != h:
            frame = cv2.resize(frame, (w, h))
        _, found = det.detect(frame)
        faces = [] if found is None else [
            [round(float(x + fw / 2), 1), round(float(y + fh / 2), 1), round(float(fw), 1), round(float(fh), 1),
             round(float(s), 3)] for x, y, fw, fh, *_, s in found]
        print(json.dumps({"t": round(time.time() - t0, 3), "size": [w, h], "faces": faces}), flush=True)
        if out is not None:
            now = time.time(); fps += (1 / max(now - last, 1e-3) - fps) * 0.05; last = now
            draw(frame, faces, fps)
            out.write(frame)


if __name__ == "__main__":
    main()
