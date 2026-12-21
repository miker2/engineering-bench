"""The multipart MJPEG format: reading ffmpeg's output, writing it to browsers."""

BOUNDARY = "frame"
CONTENT_TYPE = f"multipart/x-mixed-replace; boundary={BOUNDARY}"


def read_parts(stream):
    """Yield each JPEG from a multipart stream that has Content-Length headers.

    Stops at end of stream. A truncated last part is dropped.
    """
    while True:
        line = stream.readline()
        if not line:
            return
        if not line.startswith(b"--"):
            continue
        length = None
        while True:  # part headers, up to a blank line
            line = stream.readline()
            if not line:
                return
            if line in (b"\r\n", b"\n"):
                break
            name, _, value = line.decode("latin-1").partition(":")
            if name.strip().lower() == "content-length":
                try:
                    length = int(value)
                except ValueError:
                    length = None
        if length is None:
            continue
        data = stream.read(length)
        if len(data) < length:
            return
        yield data


def part(jpeg):
    """One frame of a multipart response."""
    return (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n"
            .encode() + jpeg + b"\r\n")
