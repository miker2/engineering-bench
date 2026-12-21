# picam

Streams a Raspberry Pi camera module over the network as hardware-encoded
H.264, so [camstream](../camstream/README.md) on another machine can view,
record and analyse it like a local camera.

The Pi only captures and encodes (`rpicam-vid`); everything else runs on the
machine with camstream.

## Install on the Pi

On Raspberry Pi OS (Bookworm or later), with the camera connected:

    mkdir -p ~/.config/systemd/user ~/.config/picam
    cp picam-stream.service ~/.config/systemd/user/
    cp stream.env.example ~/.config/picam/stream.env    # optional: change settings
    sudo loginctl enable-linger "$USER"                 # run without being logged in
    systemctl --user daemon-reload
    systemctl --user enable --now picam-stream

Check it with `systemctl --user status picam-stream`. After editing
`stream.env`, run `systemctl --user restart picam-stream`.

## Add it to camstream

In the camstream page, add the network stream `tcp://<pi-host>:8888`, or from
Python:

    from camstream import CamstreamClient
    cam = CamstreamClient()
    source_id = cam.add_url("tcp://pi-b-plus.local:8888", "Pi camera")
    cam.start(source_id, fps=30)    # fps must match the stream's FPS

The stream is bare H.264 with no timing, so tell camstream its frame rate.
It serves one viewer at a time; camstream is that viewer.

## Frame rates

The Camera Module v2 offers 640x480 at up to 200 fps, but the processor sets
the real limit. Measured with `rpicam-vid` at 640x480:

| Pi | Achieved |
| --- | --- |
| Pi 1 B+, stock 700 MHz | about 25-29 fps whatever was requested |
| Pi 1 B+, Turbo overclock | about 77-79 fps (76.6 when asking for 90) |

On a Pi 1 the limit is the Pi, not the camera or the H.264 encoder:
capturing without encoding, or raw frames, was no faster. The Turbo preset
(`sudo raspi-config`, Performance Options, Overclock) roughly tripled the
rate, since it also doubles the graphics core clock that runs the camera's
image processing. It needs a solid power supply (3 A used here; check
`vcgencmd get_throttled` reads `0x0`). A Pi 4 or 5 should go faster still.

Set `FPS` in `stream.env` to a rate the Pi can sustain (e.g. 75 on an
overclocked Pi 1), and start camstream with the same `fps`.

At high frame rates each frame gets at most 1/fps of exposure, so more light
is needed.
