# RAGNAR V2 CAD — FTC 9225 Dynamite Social Club

**Engineering review snapshot. Not a fabrication release.** The editable source for the design studies is here, together with selected measured CAD results. The drivetrain code and default branch are not part of this change.

## Latest: lead paddle lift, still HOLD

Start with [CURRENT.md](CURRENT.md) for the lead configuration, open build gates and motor count. [Transfer evidence](transfer/REVIEW-STATUS.md) links the comparison studies.

The [I33 common receiver slider](shooter/P11-upper-handoff/whole-path/I33-slider/I33-COMMON-SLIDER-HOLD.md) includes editable BREP, source, and mode-change checks. Both endpoints clear in CAD; intermediate clearance is only 0.615 mm. Review only.

The [I35–I36 integrated review](integration/I35-I36-HOLD/README.md) puts the current subsystems in one model and checks the upper ball departure in it. This is not a print or assembly release.

## Start here

- `studies/foundation` — Astra's recovered assembly, shared inputs, and coordinate system.
- `studies/components` — chassis, yaw, hood, and motor subassemblies.
- `studies/lower` — floor pickup and paired upper/lower powered transfer banks.
- `studies/upper` — all-yaw receiver, powered wheels, hood inlet, and R93 removable keeper.
- `studies/astra_replay` — independent recheck of the R93 baseline. The working Codex session can be ahead of this snapshot.

The full-size collision studies were authored against the original fixture collection. Archived workbench paths are normalized in this copy. Generated caches, raw third-party STEP files, and private archive identifiers are not included. Full integrated replay requires restoring the matching fixture set. This is editable geometry code, not a clean-clone full-robot build. The local guide check below does run from this folder.

## Run the local exact-geometry check

In a Python 3.11 or 3.12 environment: `pip install -r requirements.txt`, then run `python replay_guide.py`. It reconstructs the R86 guide and R93 rail and keeper from text sources, tests the full 28 mm of travel by solid intersection, and writes two labelled **HOLD** BREP snapshots to a temporary directory. It does not replay interference against the rest of the robot or prove ball traction.

## Scope when reviewing
Run `bash verify_local.sh` for the public subset. The R93 keeper study and R99 with R53 are historical evidence, not the current transfer. Start with the dedicated paddle drive and follow both handoffs in CURRENT.md. Keep Pollen-down starting size and the actual usable turret range separate from isolated comparison claims.
