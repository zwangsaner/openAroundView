"""Local-only CUDA IPC ring for the Isaac Sim to NVENC handoff."""

import fcntl
import struct

import warp as wp


@wp.kernel
def _nv12(rgb: wp.array3d(dtype=wp.uint8), dst: wp.array2d(dtype=wp.uint8), base: int, height: int):
    # BT.601 limited range. One thread owns a 2x2 luma block and its interleaved UV pair.
    by, bx = wp.tid()
    y = by * 2
    x = bx * 2
    rs = int(0)
    gs = int(0)
    bs = int(0)
    for i in range(2):
        for j in range(2):
            r = int(rgb[y+i, x+j, 0])
            g = int(rgb[y+i, x+j, 1])
            b = int(rgb[y+i, x+j, 2])
            rs += r
            gs += g
            bs += b
            dst[base+y+i, x+j] = wp.uint8(16 + ((66*r + 129*g + 25*b + 128) >> 8))
    dst[base+height+by, x] = wp.uint8(128 + ((-38*rs - 74*gs + 112*bs + 512) >> 10))
    dst[base+height+by, x+1] = wp.uint8(128 + ((112*rs - 94*gs - 18*bs + 512) >> 10))


class Nv12Ring:
    """Only metadata crosses the private shared directory. The reader leases a slot through NVENC."""

    def __init__(self, directory, width, height, device):
        self.device = device
        self.pitch = (width + 255) // 256 * 256
        self.dim = (height // 2, width // 2)
        self.slots = []
        # IPC needs dedicated allocations, not slices of Warp's allocator pool.
        with wp.ScopedMempool(device, enable=False):
            for i in range(3):
                planes = wp.empty((6 * height, self.pitch), dtype=wp.uint8, device=device)
                guard = (directory / f"slot{i}.lock").open("w+b", buffering=0)
                handle = planes.ipc_handle()
                if not any(handle):
                    raise RuntimeError("Cannot export NV12 camera surfaces")
                self.slots.append((planes, guard, handle.hex()))

    def store(self, frames, seq):
        for index in range(3):
            slot = (seq + index) % 3
            planes, guard, handle = self.slots[slot]
            try:
                fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            try:
                guard.seek(0)
                guard.write(struct.pack("<Q", 0))
                for i, frame in enumerate(frames):
                    height = frame.shape[0]
                    wp.launch(_nv12, dim=self.dim, inputs=[frame, planes, i * height * 3 // 2, height],
                              device=self.device)
                wp.synchronize_stream(wp.get_stream(self.device))
                guard.seek(0)
                guard.write(struct.pack("<Q", seq))
                return dict(gpuSlot=slot, gpuHandle=handle, pitch=self.pitch)
            finally:
                fcntl.flock(guard, fcntl.LOCK_UN)
        raise RuntimeError("No free HIL camera slot")
