# Inspecting input issues in Motion Lab

Open a [Motion Lab HTML export](solver.md) in a browser. Replay and synthetic exports include the full history locally. Live mode shows current readings only.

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

An explicit issue takes precedence over a reading, including during recovery. Ready means an input is present without an issue; the solver may still be calibrating. Counts reflect exported frames, so brief problems between samples can be missed.

The viewer indexes changes once on load. Each strip uses at most 160 intervals, with any issue taking precedence within its interval. A short problem can therefore look wider than its actual duration. The timeline shows up to 32 marker buttons depending on available width. Grouping preserves individual frame destinations, and stepping between issues uses binary search.
