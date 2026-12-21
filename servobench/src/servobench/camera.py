"""Camera frames and recordings, through camstream."""

import io

import numpy as np
from camstream import CamstreamClient
from PIL import Image


class Camera:
    """One camstream source, giving frames as RGB float arrays."""

    def __init__(self, source_id="video4", client=None):
        self.source_id = source_id
        self.client = client or CamstreamClient()

    def ensure_streaming(self, **options):
        return self.client.ensure_streaming(self.source_id, **options)

    def frame(self):
        """The latest frame, shape (height, width, 3), values 0-255."""
        jpeg = self.client.snapshot(self.source_id)
        return np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB")).astype(float)

    def frames(self, n):
        return [self.frame() for _ in range(n)]

    def recording(self, name):
        """Context manager: records H.264 for the duration of a with-block."""
        return self.client.recording(self.source_id, name)
