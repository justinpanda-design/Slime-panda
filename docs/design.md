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
