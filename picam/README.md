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
| Pi 1 B+ (Pi OS Trixie) | about 25-29 fps whatever was requested; about 23-30 fps delivered to camstream over Wi-Fi |

On a Pi 1 the processor, not the camera or the H.264 encoder, is the limit:
capturing without encoding, or raw frames, was no faster. A Pi 4 or 5 runs
the same setup much faster.

At high frame rates each frame gets at most 1/fps of exposure, so more light
is needed.
