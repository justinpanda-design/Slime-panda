# Inspecting input issues in Motion Lab

Open a [Motion Lab HTML export](solver.md) in a browser. Replay and synthetic exports include the full history locally. Live mode shows current readings only.

## Read the current frame

**Sensor inputs** lists each reported role with its state, age since the
host received the orientation, and confidence. Tab to the diagnostics panel
to scroll it with the keyboard. Pause replay for a stable reading.

- **Fresh** means the reading is younger than the tracking deadline
  (currently 100 ms) with no reported issue. Age excludes time before
  receipt. Confidence scales prediction and can fall with age or irregular
  arrivals. It cannot measure pose accuracy or network delay.
- **Stale**, **Offline**, **Sensor error**, **No board**, **No sensor** or
  **Waiting** explain why a role is unavailable. Check the connection,
  assignment and sensor state before recalibrating.
- **Recovering** can show **No reading published** while a burst settles.
  A **Raw pose** with **0%** confidence means prediction is suppressed
  until separately timed input returns. The raw orientation can still
  drive a segment after calibration. A positive value below 0.5% displays
  as **<1%** so it stays distinct from zero.
- **Unknown** means the frame lacks that metric. Older frames without an
  age can still show **Ready**. An explicit issue takes priority; without
  one, an expired age counts as stale and zero confidence as recovering.

## Compare two frames

Select **Pin current pose** on a solved frame. Playback pauses. Seek to
another frame to see the pinned skeleton as dashed lines. Displacement
is the root mean square of the 3D distances between corresponding joints,
including inferred joints, in the original solver coordinates. It includes
translation and intended motion; it cannot identify drift on its own.
When the current pose is unavailable, comparison pauses until a solved
frame returns. **Clear pinned pose** removes the overlay.

## Find an issue

A **◆** above the frame slider marks the start of an input issue or a change of reason, including an issue present on the first frame. For example, `stale → recovering → ready` produces markers at stale and recovering. Simultaneous changes share one marker.

- Click a marker or focus it with Tab and press Enter or Space. Playback pauses and the sensor panel reports the frame, elapsed time and affected roles.
- **◆+** groups nearby changes. Activate it repeatedly to cycle through the group. **Previous input issue** and **Next input issue** move one change frame at a time and wrap at either end.
- Use the slider or left and right arrows to inspect adjacent frames. The focused 3D view uses arrows for camera rotation. The slider's accessible value includes the frame number, time and active issues.

## Read sensor health history

Each role has a strip spanning the same frame range as the slider. The vertical line follows playback. Green means ready, purple indicates an issue, and gray means no reading or issue was recorded. The text gives exact ready and per-reason frame counts. **Next issue** visits only that role's changes. Its count is the number of starts and changes, so a continuous stale period of 30 frames counts as one start and 30 stale frames.

**Next return to ready** pauses on the first ready frame immediately
following an issue for that role. It wraps and skips gaps with no data.
The slider describes returns in text. A ready input can arrive while the
solver is still calibrating.

Lowest confidence and oldest reading use ready frames only, ignoring
missing ages. The suppression count includes only published zero-confidence
readings and can overlap the recovering count. Counts reflect exported
frames, so brief problems between samples can be missed.

The viewer indexes changes once on load. Each strip uses at most 160 intervals, with any issue taking precedence within its interval. A short problem can therefore look wider than its actual duration. The timeline shows up to 32 marker buttons depending on available width. Grouping preserves individual frame destinations, and stepping between issues uses binary search.

## Check the diagnostics offline

Run `.\dev.cmd test --offline --locked --bin SlimePanda viewer::diagnostics`
to check the exported frame data. To exercise the UI too, set
`PANDA_DIAGNOSTICS_TEST_HTML` to a new temporary `.html` path for that
command. Open the generated five-frame synthetic fixture locally and
check for **Diagnostics passed** below the controls. Select **Next return
to ready** for hip: playback should pause on frame 5 at 8 ms and 50%.
Step back once to see the recovering raw pose at 2 ms and 0%.
