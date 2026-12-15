"""Forward a JPEG image2pipe stream from stdin to a local rharness camera source."""

import argparse
import re
import sys
import time
from collections.abc import Iterator
from contextlib import closing
from http.client import HTTPConnection, HTTPException
from typing import BinaryIO

MAX_FRAME_BYTES = 1024 * 1024  # rharness camera ingress limit


def jpeg_frames(stream: BinaryIO) -> Iterator[bytes]:
    """Frame consecutive JPEGs without mistaking a marker in metadata for end of image."""
    while start := stream.read(2):
        yield _jpeg_frame(stream, start)


def _jpeg_frame(stream: BinaryIO, start: bytes) -> bytes:
    if start == b"\xff":
        raise ValueError("Truncated JPEG start")
    if start != b"\xff\xd8":
        raise ValueError("Expected a JPEG start marker")
    frame = bytearray(start)

    def read(count: int) -> bytes:
        if len(frame) + count > MAX_FRAME_BYTES:
            raise ValueError("JPEG frame exceeds 1 MiB")
        data = stream.read(count)
        if len(data) != count:
            raise ValueError("Truncated JPEG frame")
        frame.extend(data)
        return data

    scanning = saw_scan = False
    while True:
        if read(1) != b"\xff":
            if scanning:
                continue
            raise ValueError("Expected a JPEG segment marker")
        marker = read(1)[0]
        while marker == 0xFF:  # Marker fill bytes.
            marker = read(1)[0]
        if scanning and (marker == 0 or 0xD0 <= marker <= 0xD7):
            continue  # A stuffed 0xFF byte or a restart marker.
        if marker == 0xD9:
            if not saw_scan:
                raise ValueError("JPEG frame has no image scan")
            return bytes(frame)
        if not 0xC0 <= marker <= 0xFE or 0xD0 <= marker <= 0xD8:
            raise ValueError("Unsupported JPEG segment marker")
        size = int.from_bytes(read(2), "big")
        if size < 2:
            raise ValueError("Invalid JPEG segment length")
        read(size - 2)  # Skip metadata, tables, or the start-of-scan header.
        scanning = marker == 0xDA
        saw_scan |= scanning


def push_frames(stream: BinaryIO, *, port: int, source: str) -> int:
    """Send each complete frame once, using the bridge's wall-clock arrival time."""
    if not 1 <= port <= 65535:
        raise ValueError("Expected a loopback port between 1 and 65535")
    if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,62}", source) is None:
        raise ValueError("Invalid camera source ID")
    count = 0
    for frame in jpeg_frames(stream):
        captured_at = time.time()
        path = f"/sensors/{source}/jpeg?captured_at={captured_at}"
        with closing(HTTPConnection("127.0.0.1", port, timeout=5)) as connection:
            connection.request("PUT", path, frame, {"Content-Type": "image/jpeg"})
            with connection.getresponse() as response:
                if response.status != 200:
                    raise RuntimeError(f"Frame {count + 1} rejected with HTTP {response.status}")
        count += 1
    return count


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, type=int, help="Local rharness HTTP port")
    parser.add_argument("--source", required=True, help="Configured camera source ID")
    args = parser.parse_args()
    try:
        count = push_frames(sys.stdin.buffer, port=args.port, source=args.source)
    except (HTTPException, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    if not count:
        parser.exit(1, "No JPEG frames received on stdin\n")
    print(f"Sent {count} JPEG frames", file=sys.stderr)


if __name__ == "__main__":
    main()
