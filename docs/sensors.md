# Independent sensor observations

The interactive profile accepts observations from configured sources. A source has its own ID, kind, provenance and freshness limit. An optional zone associates a camera with a named work area. A Wi-Fi occupancy source requires a zone. One upstream system can publish to separate source IDs for separate zones.

## Configure a local bridge

Save the following as `sources.json` and start an isolated instance. This example registers replayed camera frames and synthetic Wi-Fi occupancy estimates.

```json
[
  {"id": "phone", "kind": "camera", "provenance": "recorded", "max_age_s": 2},
  {"id": "wifi", "kind": "wifi_occupancy", "provenance": "simulated", "zone": "desk", "max_age_s": 5}
]
```

```sh
rharness --backend interactive --port 8100 --sensors sources.json
```

The CLI binds to loopback. A trusted process on the same workstation can translate an existing phone stream into individual JPEG requests. Configure `live` for a bridge publishing actual captures or occupancy estimates. Use `recorded` for replays and `simulated` for generated inputs. The operator assigns provenance in the server configuration. The server does not attest to the upstream producer or the accuracy of its observations.

### Camera frames

Send one complete JPEG in each request. The bridge chooses the frame rate and can skip frames. JPEGs can be at most 1 MiB, 4,194,304 pixels and 4,096 pixels per side. Resize or encode frames upstream when needed.

```sh
captured_at=$(python -c 'import time; print(time.time())')
curl --fail-with-body -X PUT -H 'Content-Type: image/jpeg' \
  --data-binary @frame.jpg \
  "http://127.0.0.1:8100/sensors/phone/jpeg?captured_at=$captured_at"
```

The example timestamps the release of an existing frame into a replay. For a time-aligned replay, translate the original capture timeline to the replay start time and preserve the intervals. For a live stream, provide the actual capture timestamp in Unix seconds and synchronize the producing and receiving clocks.

For a recorded phone clip, the optional [JPEG bridge](../scripts/push_frames.py) reads consecutive JPEGs from standard input. For example, run the following from the checkout with FFmpeg installed and the configuration above.

```sh
ffmpeg -nostdin -re -i phone-recording.mp4 -vf 'fps=2,scale=640:-2' -c:v mjpeg -f image2pipe pipe:1 |
  .venv/bin/python scripts/push_frames.py --port 8100 --source phone
```

The bridge stamps each complete frame on arrival and sends it once to loopback. It cannot measure time spent buffered upstream. For live camera freshness, use a producer that supplies actual capture timestamps to the PUT endpoint. An arbitrary phone view needs its own calibration and perception code before it can guide a robot. The desk example assumes a specific camera pose, field of view, aspect ratio and tray location.

### Device-free Wi-Fi occupancy

Publish an occupancy estimate from a compatible upstream sensing system. The schema accepts a boolean `occupied` and optional `confidence` between 0 and 1. The confidence score retains the producer's meaning. The `wifi` example represents the configured `desk` zone.

```sh
captured_at=$(python -c 'import time; print(time.time())')
curl --fail-with-body -X PUT -H 'Content-Type: application/json' \
  --data '{"occupied":true,"confidence":0.8}' \
  "http://127.0.0.1:8100/sensors/wifi/occupancy?captured_at=$captured_at"
```

This schema expects a producer that already derives occupancy from its Wi-Fi measurements. The producer is responsible for collection, CSI processing, calibration and zone coverage. The simulated desk guard requires a fresh unoccupied estimate from every configured desk Wi-Fi source before each desk tick. The example above blocks the desk. Submit a newer `occupied=false` sample to test simulated clearance, then keep it fresh. Confidence is reported to clients and is not used as a threshold. With no desk source configured, robot exclusion still applies. This input is unsuitable for physical safety decisions.

## Read observations from MCP

Call `get_world_state` to discover configured sources and their observation status in its `sensors` list. Use `read_sensor` with the source ID to retrieve an individual observation, including MCP image content for a fresh camera sample. Camera bytes are excluded from the bulk listing. The agent receives the sensor observation schema, and experiment ground truth stays in the evaluator.

| Status | Meaning |
| --- | --- |
| `missing` | The source is configured and has no accepted sample yet. |
| `fresh` | The newest accepted sample is younger than `max_age_s`. Its payload is available. |
| `stale` | The newest accepted sample has reached `max_age_s`. Its timing is available and its payload is withheld. |

Freshness starts with the nonnegative difference between the server wall clock at receipt and the source capture timestamp. It advances on the server's monotonic clock after receipt. Capture timestamps must be finite and at most 0.5 seconds ahead of server time. Each accepted capture timestamp must be strictly newer than the last one for its source. Failed submissions leave the last accepted sample intact. A fresh `occupied=false` is an estimate of empty space. A missing or stale estimate leaves occupancy unknown.

The process retains the latest accepted sample for at most 32 configured sources. Updates replace existing samples, and a process restart clears all samples. The server receives uploads from local producers and exposes the latest snapshot. Use the loopback instance with clients you trust to publish and read the configured feeds.
