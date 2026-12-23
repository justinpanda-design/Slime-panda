# Slime Panda

The motion viewer keeps the panda and its bamboo sprout in one inline SVG. The
mark is decorative; the solver state and source always appear in text.
System fonts and embedded styles keep exported replays usable offline.

| Token | Light | Dark | Use |
| --- | --- | --- | --- |
| Paper | `#fffefa` | `#18221f` | Panels and joint centers |
| Ink | `#192c26` | `#f5faf5` | Primary text |
| Bamboo | `#126648` | `#91e5ac` | Sensor-driven circles, playback, calibration |
| Lavender | `#7146ac` | `#c9adff` | Inferred squares and keyboard focus |

Canvas and controls share CSS color tokens. System follows the device theme;
Light and Dark override it. The viewer remembers the selection when local
storage is available. On narrow screens, metrics stack below the skeleton
and playback stays at the bottom.

- **Replay:** Space toggles playback. Left and Right pause and step one frame.
  Scrubbing also pauses. Focused buttons and the theme picker retain native
  activation. Reduced motion starts replays paused and disables bar transitions.
- **Camera:** Focus the skeleton to rotate with arrows and zoom with `+` or `-`.
  Drag and scroll do the same. Selecting a preset resets zoom.
- **Live:** The skeleton follows incoming data even with reduced motion.
  Session time replaces replay controls.

## Desktop architecture (proposed)

The [first Windows client](desktop.md) implements the replay portion with
WPF and a private Rust process. This keeps the existing viewer and server
independent. The live connection, configuration and setup flows below
remain proposals.

Keep the server independently runnable. It owns device discovery, identity,
role assignments, capture, timing, calibration and solving. Tracking decides
freshness and prediction eligibility. The bridge owns driver publication
and invalidation. Closing or restarting a window must leave both running.

Motion Lab is the read-only reference client. A standalone export embeds
the frames and renderer; live mode polls the optional loopback `/frame`
snapshot. A slow view may skip frames. Never queue rendering on the tracker
thread or use displayed frames as driver input. The existing viewer module
also schedules solves and receives anchors; separate those responsibilities
from presentation before adding a desktop shell.

For desktop, expose versioned local snapshots with explicit units, role IDs
and optional diagnostics. Keep configuration commands separate, validate
them in the server and acknowledge changes before showing success. Do not
turn the viewer GET routes into controls. Keep recordings local and make
sharing an explicit action. A disconnected client should discard stale
state and request a new snapshot on reconnect.

### Delivery order

1. Make setup and recovery understandable: connection and battery status,
   explicit role confirmation, calibration with seated alternatives, then
   preview and [input diagnostics](motion-lab.md). Test keyboard-only setup,
   screen readers, narrow windows, reduced motion and both themes.
2. Check reconnects, slow consumers and window restarts with synthetic
   playback. Compare server tick misses with the client open and closed.
   Measure first setup and repeat setup against five minutes and 30 seconds.
3. Compare a native shell with Tauri/WebView2 on accessibility, startup,
   packaging and server timing before selecting one. Defer optional overlays
   and playspace tools until setup and recovery are reliable.
