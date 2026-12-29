"""RealSense depth over raw V4L2, with no librealsense: Z16 frames from the depth node.

This file runs on the machine the camera is plugged into (needs only Python
and numpy) and is started there by depth.RemoteDepth over SSH. Reading the
depth node directly leaves the camera's other streams (colour, infrared)
free for other programs.

Usage: python3 rs_v4l2_depth.py [DEVICE]   (default /dev/video0)

Protocol on stdin/stdout: for each line "g N" read, capture N frames and
write one 848x480 little-endian uint16 frame (per-pixel median of the valid
readings, 0 = no data). "q" quits.
"""
import fcntl, mmap, os, select, struct, sys
import numpy as np

DEV, W, H, FPS = (sys.argv[1] if len(sys.argv) > 1 else "/dev/video0"), 848, 480, 30
BUF_TYPE_CAPTURE, MEMORY_MMAP, FIELD_NONE = 1, 1, 1
VIDIOC_S_FMT, VIDIOC_REQBUFS, VIDIOC_QUERYBUF = 0xC0D05605, 0xC0145608, 0xC0585609
VIDIOC_QBUF, VIDIOC_DQBUF, VIDIOC_STREAMON, VIDIOC_STREAMOFF = 0xC058560F, 0xC0585611, 0x40045612, 0x40045613
VIDIOC_S_PARM = 0xC0CC5616
Z16 = struct.unpack("<I", b"Z16 ")[0]


def ioctl(fd, req, buf):
    b = bytearray(buf)
    fcntl.ioctl(fd, req, b, True)
    return b


def main():
    fd = os.open(DEV, os.O_RDWR)
    fmt = bytearray(208)
    struct.pack_into("<I", fmt, 0, BUF_TYPE_CAPTURE)
    struct.pack_into("<IIII", fmt, 8, W, H, Z16, FIELD_NONE)
    fmt = ioctl(fd, VIDIOC_S_FMT, fmt)
    w, h, pf = struct.unpack_from("<III", fmt, 8)
    if (w, h, pf) != (W, H, Z16):
        sys.exit(f"device gave {w}x{h} {struct.pack('<I', pf)}")
    parm = bytearray(204)
    struct.pack_into("<I", parm, 0, BUF_TYPE_CAPTURE)
    struct.pack_into("<II", parm, 4 + 8, 1, FPS)      # timeperframe = 1/FPS
    ioctl(fd, VIDIOC_S_PARM, parm)

    req = bytearray(20); struct.pack_into("<III", req, 0, 4, BUF_TYPE_CAPTURE, MEMORY_MMAP)
    count = struct.unpack_from("<I", ioctl(fd, VIDIOC_REQBUFS, req), 0)[0]
    maps = []
    for i in range(count):
        b = bytearray(88); struct.pack_into("<II", b, 0, i, BUF_TYPE_CAPTURE); struct.pack_into("<I", b, 60, MEMORY_MMAP)
        b = ioctl(fd, VIDIOC_QUERYBUF, b)
        offset, length = struct.unpack_from("<I", b, 64)[0], struct.unpack_from("<I", b, 72)[0]
        maps.append(mmap.mmap(fd, length, mmap.MAP_SHARED, mmap.PROT_READ, offset=offset))
        ioctl(fd, VIDIOC_QBUF, b)
    fcntl.ioctl(fd, VIDIOC_STREAMON, struct.pack("<I", BUF_TYPE_CAPTURE))

    def frame():
        b = bytearray(88); struct.pack_into("<I", b, 4, BUF_TYPE_CAPTURE); struct.pack_into("<I", b, 60, MEMORY_MMAP)
        b = ioctl(fd, VIDIOC_DQBUF, b)
        i, used = struct.unpack_from("<II", b, 0)
        a = np.frombuffer(maps[i], dtype="<u2", count=W * H).reshape(H, W).copy()
        ioctl(fd, VIDIOC_QBUF, b)
        return a

    for _ in range(30):          # let auto-exposure settle
        frame()
    sys.stderr.write("ready\n"); sys.stderr.flush()
    out = sys.stdout.buffer
    try:
        while True:
            # keep the queue drained so the frames we return are fresh
            while not select.select([sys.stdin], [], [], 0)[0]:
                frame()
            line = sys.stdin.readline().split()
            if not line or line[0] == "q":
                break
            n = int(line[1]) if len(line) > 1 else 6
            stack = np.stack([frame() for _ in range(n)]).astype(np.float32)
            stack[stack == 0] = np.nan
            med = np.nanmedian(stack, axis=0)
            out.write(np.nan_to_num(med, nan=0).astype("<u2").tobytes()); out.flush()
    finally:
        fcntl.ioctl(fd, VIDIOC_STREAMOFF, struct.pack("<I", BUF_TYPE_CAPTURE))
        os.close(fd)


if __name__ == "__main__":
    import warnings; warnings.filterwarnings("ignore")
    main()
