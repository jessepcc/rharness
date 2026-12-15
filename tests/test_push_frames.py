from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, HTTPServer
from io import BytesIO
from threading import Thread
from types import SimpleNamespace

import pytest
from PIL import Image

from scripts import push_frames


def jpeg(color, *, progressive=False):
    output = BytesIO()
    Image.new("RGB", (16, 16), color).save(output, "JPEG", progressive=progressive)
    return output.getvalue()


@contextmanager
def receiver(status=200):
    received = []

    class Handler(BaseHTTPRequestHandler):
        def do_PUT(self):
            length = int(self.headers["Content-Length"])
            received.append((self.path, self.headers["Content-Type"], self.rfile.read(length)))
            self.send_response(status)
            self.end_headers()

        def log_message(self, *_args):
            pass

    with HTTPServer(("127.0.0.1", 0), Handler) as server:
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
        worker.start()
        try:
            yield server.server_port, received
        finally:
            server.shutdown()
            worker.join()


def test_sends_each_jpeg_with_its_own_arrival_time(monkeypatch):
    frames = (jpeg("red"), jpeg("green", progressive=True), jpeg("blue"))
    stamps = iter([120.125, 120.250, 121.125])
    monkeypatch.setattr(push_frames, "time", SimpleNamespace(time=stamps.__next__))
    with receiver() as (port, received):
        count = push_frames.push_frames(BytesIO(b"".join(frames)), port=port, source="my_phone")
    assert count == 3
    assert received == [
        (f"/sensors/my_phone/jpeg?captured_at={stamp}", "image/jpeg", frame)
        for stamp, frame in zip((120.125, 120.250, 121.125), frames, strict=True)
    ]


def test_eoi_bytes_in_a_jpeg_comment_are_not_a_boundary():
    original = jpeg("blue")
    comment = b"example \xff\xd9 is not the end"
    segment = b"\xff\xfe" + (len(comment) + 2).to_bytes(2, "big") + comment
    annotated = original[:2] + segment + original[2:]
    assert list(push_frames.jpeg_frames(BytesIO(annotated + original))) == [annotated, original]


@pytest.mark.parametrize(
    ("stream", "error"),
    [
        (b"no image", "Expected a JPEG start"),
        (b"\xff", "Truncated"),
        (b"\xff\xd8\xff\xdb\x00\x01", "Invalid JPEG segment length"),
        (b"\xff\xd8\xff\xd9", "no image scan"),
        (jpeg("red")[:-1], "Truncated"),
        (jpeg("red") + b"\xff\xd8", "Truncated"),
    ],
)
def test_invalid_and_truncated_frames_raise(stream, error):
    with pytest.raises(ValueError, match=error):
        list(push_frames.jpeg_frames(BytesIO(stream)))


def test_size_limit_is_enforced_before_waiting_for_segment_payload():
    segment = b"\xff\xfe\xff\xff" + bytes(65533)
    prefix = b"\xff\xd8" + segment * (push_frames.MAX_FRAME_BYTES // len(segment))
    with pytest.raises(ValueError, match="exceeds 1 MiB"):
        list(push_frames.jpeg_frames(BytesIO(prefix + segment[:4])))


def test_rejected_put_stops_before_forwarding_more_frames():
    frame = jpeg("red")
    with receiver(422) as (port, received):
        with pytest.raises(RuntimeError, match="Frame 1 rejected with HTTP 422"):
            push_frames.push_frames(BytesIO(frame * 2), port=port, source="camera")
    assert len(received) == 1


@pytest.mark.parametrize(("port", "source"), [(0, "camera"), (1, "remote/path")])
def test_rejects_invalid_destination_arguments(port, source):
    with pytest.raises(ValueError):
        push_frames.push_frames(BytesIO(), port=port, source=source)
