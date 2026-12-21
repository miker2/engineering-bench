# camstream

Watch, snapshot and record cameras from a browser or a script. It finds local
USB/V4L2 cameras, and you can add network streams (RTSP, HTTP, or raw H.264 over
`tcp://`, e.g. a Raspberry Pi camera via [picam](../picam/README.md)). It needs only
Python 3.9+ and `ffmpeg`.

## Install and run

    pip install -e ./camstream          # from the engineering-bench repo root
    camstream                        # or: python -m camstream
    camstream --print-url            # the access links, with the token

As a user service: check `ExecStart` in `camstream.service` points at your
`camstream` (`which camstream`), then:

    ln -s "$PWD/camstream/camstream.service" ~/.config/systemd/user/
    systemctl --user daemon-reload

    systemctl --user restart camstream
    systemctl --user enable camstream      # start at boot

Open a link once and the browser remembers the token. The token lives in
`~/.config/camstream/config.json`, along with any network streams you add.
Recordings go to `~/Videos/camstream/`.

If a firewall is on, other machines can't reach the port until you allow it,
e.g. with ufw, for your local network:

    sudo ufw allow from 192.168.0.0/16 to any port 8090 proto tcp

## Use from Python

    from camstream import CamstreamClient

    cam = CamstreamClient()                    # local server; token read from config
    cam.ensure_streaming("video4", format="yuyv422", size="640x480")
    jpeg = cam.snapshot("video4")              # latest frame, JPEG bytes
    with cam.recording("video4", "servo-test") as rec:
        ...                                    # do the thing being filmed
    print(rec["file"], rec["frames"])          # H.264 MP4 in ~/Videos/camstream/

`cam.stream_url("video4")` gives a live MJPEG URL for OpenCV or `ffplay`.
Camera IDs like `video4` come from the kernel and can change after unplugging
or a restart; `cam.sources()` lists the current ones.

## Layout

Each module has one job, and only `http.py` knows about HTTP:

| Module | Responsibility |
| --- | --- |
| `config.py` | Settings file, token, paths, hiding passwords in URLs |
| `sources.py` | `Source`, `Options`, and `SourceRegistry`: finding cameras and saved streams |
| `ffmpeg.py` | Building ffmpeg command lines (pure; runs nothing) |
| `mjpeg.py` | Reading and writing multipart MJPEG |
| `stream.py` | `Stream`: one ffmpeg per source, frames shared with every reader; `StreamManager` |
| `recording.py` | `Recorder` (live frames to H.264 MP4) and `RecordingStore` (the folder) |
| `service.py` | `CamService`: everything camstream can do, raising `NotFound`, `Conflict` or `ValueError` |
| `http.py` | Access control, routes, MJPEG and file responses |
| `cli.py` | Wires it together and runs the server |
| `client.py` | `CamstreamClient` for scripts |
| `static/index.html` | The control page |

## HTTP API

Send the token as `Authorization: Bearer <token>`:

| Request | Does |
| --- | --- |
| `GET /api/sources?refresh=1` | Lists sources and stream status; `refresh` rescans cameras |
| `POST /api/streams/<id>/start` `{"format","size","fps","quality"}` | Starts a stream; every field is optional |
| `POST /api/streams/<id>/stop` | Stops it |
| `GET /stream/<id>.mjpg` | Live MJPEG |
| `GET /snapshot/<id>.jpg` | One JPEG; works when not streaming too |
| `POST /api/streams/<id>/record/start` `{"name"}` | Records to H.264 MP4 |
| `POST /api/streams/<id>/record/stop` | Stops; returns file name and frame count |
| `GET /api/recordings` | Lists recordings, newest first |
| `GET /recordings/<file>` | Plays (with seeking) or downloads (`?download=1`) one |
| `DELETE /api/recordings/<file>` | Deletes one |
| `POST /api/urls` `{"name","url"}` | Adds a network stream |
| `DELETE /api/urls/<id>` | Removes it |

## Tests

    python -m unittest discover -s camstream/tests

They use ffmpeg's built-in test pattern, so no camera is needed.

## Notes

- Each source runs as one `ffmpeg`, shared by every viewer and recorder. It keeps
  running until stopped, even with nobody watching.
- Recordings are timed by when each frame arrived, so they play at real speed
  even when a camera slows down in dim light. They're fragmented MP4, so they
  stay playable if recording is cut off.
- Video is re-encoded to MJPEG at the chosen quality: pick Medium or Low
  for remote viewing.
- A camera can only be used by one program at a time.
