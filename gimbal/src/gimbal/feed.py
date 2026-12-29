"""Latest frame from a WebRTC (WHEP) video stream, such as MediaMTX's /<path>/whep."""

import asyncio
import threading
import time
import urllib.request

import numpy as np


class WhepFeed:
    """Receives a WHEP stream in a background thread and keeps the newest frame.

    Frames are numpy arrays resized to `size` (width, height): greyscale by
    default, or RGB with mode="RGB".
    """

    def __init__(self, url, size=(640, 360), connect_timeout=40, mode="L"):
        self.url, self.size, self.mode = url, size, mode
        self.frame, self.stamp, self.error = None, 0.0, None
        self._ready = threading.Event()
        threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True).start()
        if not self._ready.wait(connect_timeout):
            raise RuntimeError(f"no video from {url}: {self.error or 'timed out'}")

    async def _run(self):
        from aiortc import RTCPeerConnection, RTCSessionDescription
        try:
            pc = RTCPeerConnection()
            pc.addTransceiver("video", direction="recvonly")
            forever = asyncio.Event()

            @pc.on("track")
            def on_track(track):
                async def pull():
                    while True:
                        f = await track.recv()
                        self.frame = np.asarray(f.to_image().convert(self.mode).resize(self.size))
                        self.stamp = time.time()
                        self._ready.set()
                asyncio.ensure_future(pull())

            await pc.setLocalDescription(await pc.createOffer())
            while pc.iceGatheringState != "complete":
                await asyncio.sleep(0.05)
            req = urllib.request.Request(self.url, data=pc.localDescription.sdp.encode(),
                                         headers={"Content-Type": "application/sdp"}, method="POST")
            answer = await asyncio.to_thread(lambda: urllib.request.urlopen(req, timeout=30).read().decode())
            await pc.setRemoteDescription(RTCSessionDescription(answer, "answer"))
            await forever.wait()
        except Exception as e:   # reported by the constructor's timeout
            self.error = e

    def after(self, t, timeout=5.0):
        """The first frame received at or after time.time() == t."""
        end = time.time() + timeout
        while self.stamp < t:
            if time.time() > end:
                raise RuntimeError("the video feed stopped")
            time.sleep(0.02)
        return self.frame.copy()
