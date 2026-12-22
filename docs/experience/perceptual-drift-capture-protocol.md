# Perceptual-drift capture protocol (software-only)

Status: proposed. This protocol applies to a `drift_minimal` rehearsal capture. It does **not** validate drone hardware, trainer input, installation behavior, or viewer experience.

## 1. Purpose and claim limit

Produce one 10–30 second moving image plus stills that shows **accumulation through layered offsets** from a seed image, and state whether it extends or differs from the existing `drift_minimal` sequence.

Public-safe claim:

> perceptual-drift is an experimental visual sketch in which accumulation through layered offsets shifts perception over time.

Do not use this capture to claim installation maturity, performance-system operation, viewer study, trainer hardware, or interactive audience response.

## 2. Preconditions

- Repo, commit, virtualenv, and Pillow available.
- Software-only rehearsal: no drone, no trainer hardware, no audience, no camera input, no audio.
- Closed room or clean desktop; screen recording only; hide notifications, personal files, and browser tabs.
- Recording stored locally; no cloud sync. Delete after annotation or store encrypted.
- Record OS, display scaling, window size, and screen-recorder settings.

## 3. Input

- Preferred: the script’s synthetic seed (no binary asset) or a simple test card.
- Optional: a flat, non-identifying still. No people, faces, screens with personal data, or identifiable rooms.
- Record whether the input was generated or imported, plus the seed/command.

## 4. Transformation

- Run `python3 examples/drift_minimal/drift_minimal.py` (or with `--input ...`).
- Inspect `examples/drift_minimal/drift_minimal.py` for parameter names. Record any changes. If parameters are not exposed, state that they are code-level and not varied.
- Do not change code during capture unless noted. If changed, record the commit and diff.
- Describe the transform: three sin/cos modulated offsets, color wash, layered accumulation.

## 5. Capture

- 10–30 seconds, native resolution and frame rate.
- Capture two versions if useful: with HUD (method) and without HUD (aesthetic).
- Start and stop at stable states; avoid desktop notifications and personal files.
- Keep a still at start, mid, and end.
- Name files: `YYYY-MM-DD_drift_minimal_<mechanism>_<short>.mp4` and `.json`.

## 6. Annotation

Metadata JSON fields:

```json
{
  "project": "perceptual-drift",
  "date": "YYYY-MM-DD",
  "commit": "...",
  "script": "examples/drift_minimal/drift_minimal.py",
  "input": "synthetic | path",
  "transform_params": {},
  "duration_s": 20,
  "resolution": "...",
  "fps": 30,
  "mechanism": "accumulation through layered offsets",
  "claim_supported": "...",
  "claim_not_supported": "...",
  "limitations": "...",
  "files": {"mp4": "...", "json": "..."},
  "hashes": {}
}
```

One sentence: “This sequence shows X through Y; it does not show Z.”

Compare to `drift_minimal`: extends, differs, or unchanged — and why.

## 7. Consent and boundary

- No participants, camera input, or audio for this capture.
- If extended to interactive: follow `docs/PRIVACY_ETHICS.md`; consent-off amber/grayscale, consent-on cyan/full; opt-in; non-disruptive path; bounded capture; debrief; purge; log.
- No faces or identifying data. If camera input is used, use staged/synthetic or consented material; no biometric inference.
- Storage: local; runtime data RAM-only where possible; purge after capture; no runtime data in Git, cloud, or shared drives.

## 8. Evidence return

- Add a vault note with the capture, mechanism, claim supported, claim not supported, and limitations.
- Update the project’s strongest claim only if the clip shows the mechanism and is reproducible.
- Hardware and viewer claims remain blocked.
