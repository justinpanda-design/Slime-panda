# Device registry

`serve`, `assign`, and replay commands that use saved roles share
`%LOCALAPPDATA%\SlimeVR-Next\devices.json`. If `LOCALAPPDATA` is unset, the
directory is `state/SlimeVR-Next` relative to the working directory. `--state`
selects a different directory. Keep the directory private: the registry and
its backup contain hardware addresses. Stop the server before editing or
restoring files. The application holds `devices.lock` while using the registry.

## Version 1

```json
{
  "version": 1,
  "devices": ["020000000002", "020000000001"],
  "roles": {"1:0": "chest", "2:1": "left_thigh"}
}
```

- Array position determines board number, starting at 1. Reordering devices
  changes the meaning of assignments. Up to 64 distinct IDs are allowed. Each
  is 12 lowercase hexadecimal digits; all-zero and broadcast IDs are invalid.
- Each role key is `board:sensor` in decimal with no signs or leading zeros.
  The board must exist and the sensor must be in `0`–`255`.
- Labels contain 1–32 ASCII letters, digits, underscores or hyphens and must
  be unique ignoring ASCII case. `assign` uses `-` to clear an assignment.
  A standalone `-` cannot be stored as a label.
- Unknown or duplicate fields, repeated sensor keys, malformed JSON and
  unsupported versions cause an error. The separate `--roles` file described
  in [solver.md](solver.md) continues to use a plain role map.

## Migration and recovery

A missing registry starts empty in memory. The first save writes version 1.
Opening an existing **unversioned** object containing just `devices` and
`roles` automatically migrates it, even when opening it only to read roles.
Explicit `0` and `null` versions are invalid. Validation runs before migration
and before each save. An invalid file stays in place; use a compatible build
for newer versions.

Migration saves the original bytes as `devices.json.bak` before replacing
`devices.json`. Board order and label spelling are preserved. Later saves
leave the backup alone. A retry can reuse a byte-identical backup. If the
backup differs, migration stops: archive it under another name and retry.

Updates create and sync `devices.tmp` in the same directory, then rename it
over `devices.json`. If an interrupted write leaves `devices.tmp`, stop all
instances, inspect and move the temporary file aside, then reopen the registry.
To roll back, archive the current file and copy `devices.json.bak` back to
`devices.json` with the server stopped. The backup reflects the time of
migration; later discoveries and edits must be reconciled separately.
