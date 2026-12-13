"""Bounded, length-prefixed CDR captures, independent of rosbag installations."""

import struct

MAGIC = b"NEBULA-HIL-CDR1\n"
MAX_RECORD = 16 * 1024 * 1024


class Capture:
    def __init__(self, path, limit):
        self.file = open(path, "wb")
        self.file.write(MAGIC)
        self.size = len(MAGIC)
        self.limit = limit
        self.records = 0
        self.full = False

    def add(self, data):
        if self.full:
            return
        if len(data) > MAX_RECORD or self.size + len(data) + 4 > self.limit:
            self.full = True
            return
        self.file.write(struct.pack("!I", len(data)))
        self.file.write(data)
        self.size += len(data) + 4
        self.records += 1

    def close(self):
        self.file.close()


def records(path, limit):
    consumed = len(MAGIC)
    with open(path, "rb") as stream:
        if stream.read(len(MAGIC)) != MAGIC:
            raise ValueError("Not a Nebula HIL capture")
        while header := stream.read(4):
            if len(header) != 4:
                raise ValueError("Truncated capture length")
            size = struct.unpack("!I", header)[0]
            consumed += size + 4
            if size == 0 or size > MAX_RECORD or consumed > limit:
                raise ValueError("Capture exceeds its read budget or has an invalid record")
            data = stream.read(size)
            if len(data) != size:
                raise ValueError("Truncated capture record")
            yield data
