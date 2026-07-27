# Frozen v5 raised-wheel 1.20 m/s / 60 s recorded validation

- Frozen source HEAD: `a5e24be7200b5e521c85cf88d571c12f03229795`
- Scope: raised-wheel-only; not a ground or track qualification
- Active probe verdict: `PASS`
- Active sampling duration: `60 s`
- Rosbag duration including disarmed head/tail: `72.159 s`
- RB/deadman continuously pressed: `true`
- Guard continuously armed and authorized during active window: `true`
- Candidate topology, guard topology, and motor topology: `true`
- Non-finite command or telemetry count: `0`
- VESC fault codes: `[0]`
- Minimum input voltage: `11.2 V`
- Maximum guard command: `1.2000000477 m/s`
- Maximum motor command: `5536.8002200 ERPM`
- Maximum measured VESC speed: `5998 ERPM` (about `1.300 m/s`)
- v5 positive candidate frames: `529 / 599` (`88.3139%`)
- v5 candidate range: `0.0 ... 1.2000000477 m/s`
- Rosbag SQLite integrity check: `ok`
- Rosbag SQLite messages: `33373`
- Rosbag serialized data bytes: `12267664`
- Rosbag database size: `14.2 MiB`
- `/scan_raw` messages: `701`
- `/scan` messages: `701`
- `/drive_v5_shadow` messages: `718`
- `/battle_fast2/adaptive_speed_debug` messages: `718`
- `/v5_hw/ackermann_cmd` messages: `3531`
- `/v5_hw/commands/motor/speed` messages: `3591`
- `/v5_hw/sensors/core` messages: `3563`
- `/odom` messages: `3566`
- `/joy` messages: `1385`

`/battle_fast2/front_clearance_m` was registered in the bag but the frozen v5
node did not publish messages on it during this run. The adaptive-speed debug
topic was recorded and carries the relevant clearance/reason evidence.

The scan filter used for this run removes the full radial region at or below
`0.45 m`. It is explicitly a raised-wheel rig filter and must not be reused as
a ground-track perception configuration.

## Evidence SHA256

- `rosbag/rosbag_0.db3`: `e947f909815232f6314c93f3b2b9ccb7c46b3f886f2391c56fd6f981547752a0`
- `rosbag/metadata.yaml`: `8827460c76f5ba155eafd2784774dd8a9f01ac6aa31be1c5ebff52edaadfa794`
- `active_1p2_60s_probe_01.json`: `f2a2ca4dd434c203331a7cd953927ff475f23ff15b3cf883b9a6df9d283631c5`
- `runtime_manifest.txt`: `67ea126f6303d6a1b0e5a8be4271675f385e4753839bb0ffc3ccc2a45978c572`
