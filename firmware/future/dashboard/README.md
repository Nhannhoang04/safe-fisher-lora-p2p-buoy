# Deferred Mother dashboard / JC integration

This directory is intentionally not included by any firmware sketch.

`MotherDashboard.h` contains only a fixed-buffer JSON renderer and a read-only
HTML prototype. It exists so dashboard work can resume without coupling Wi-Fi
or web-server timing to the current 1 RAK + 3 Heltec RF baseline.

Before integration:

1. Confirm what the final JC transport/runtime is.
2. Add a nonblocking Mother-only transport with bounded request/response buffers.
3. Measure RF ACK latency while clients repeatedly connect/disconnect.
4. Keep the API read-only; do not expose SOS or SF transition commands.
5. Run the full host suite and a Heltec BSP/24-hour bench soak.
