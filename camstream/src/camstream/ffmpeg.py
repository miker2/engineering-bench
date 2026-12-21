"""ffmpeg command lines. Pure functions: nothing here starts a process."""

MJPEG_BOUNDARY = "camstreamframe"
RAW_H264_FPS = 30  # assumed rate of a tcp:// H.264 stream when none is given
_NETWORK_PROTOCOLS = "rtsp,rtsps,rtmp,http,https,tcp,tls,udp,rtp,crypto"


def _input(source, opts):
    if source.kind == "v4l2":
        args = ["-f", "v4l2", "-input_format", opts.format, "-video_size", opts.size]
        if opts.fps:
            args += ["-framerate", str(opts.fps)]
        return args + ["-i", source.device]
    # Network streams: only network protocols, so a URL can't read local files.
    args = ["-protocol_whitelist", _NETWORK_PROTOCOLS, "-fflags", "nobuffer", "-flags", "low_delay"]
    if source.url.startswith("rtsp"):
        args += ["-rtsp_transport", "tcp"]
    if source.url.startswith("tcp://"):
        # A bare H.264 stream (e.g. rpicam-vid --listen) carries no timing, so
        # say what rate it was sent at instead of letting ffmpeg assume 25 fps.
        return args + ["-f", "h264", "-framerate", str(opts.fps or RAW_H264_FPS), "-i", source.url]
    args += ["-i", source.url]
    if opts.fps:
        args += ["-r", str(opts.fps)]
    return args


def _jpeg_output(opts):
    # Always re-encode: some cameras' own MJPEG lacks the tables browsers need.
    return ["-an", "-c:v", "mjpeg", "-pix_fmt", "yuvj420p", "-q:v", str(opts.quality)]


def live_mjpeg(source, opts):
    """Stream the source to stdout as multipart MJPEG (see mjpeg.read_parts)."""
    return (["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin"]
            + _input(source, opts) + _jpeg_output(opts)
            + ["-f", "mpjpeg", "-boundary_tag", MJPEG_BOUNDARY, "-"])


def single_jpeg(source, opts):
    """Write one JPEG from the source to stdout."""
    return (["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin"]
            + _input(source, opts) + _jpeg_output(opts)
            + ["-frames:v", "1", "-f", "image2pipe", "-"])


def h264_from_jpegs(path):
    """Encode JPEGs written to stdin into an H.264 MP4."""
    return ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
            # Time each frame by when it arrived, so the video plays at real
            # speed. -framerate only sets millisecond timestamp precision;
            # without it times round to 1/25 s and colliding frames are dropped.
            "-use_wallclock_as_timestamps", "1", "-framerate", "1000",
            "-f", "mjpeg", "-i", "-",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
            "-pix_fmt", "yuv420p", "-fps_mode", "vfr",
            # Fragmented MP4 stays playable even if recording is cut short.
            "-movflags", "+frag_keyframe+empty_moov+default_base_moof",
            str(path)]
