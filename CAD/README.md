# RAGNAR V2 CAD — FTC 9225 Dynamite Social Club

**Engineering review snapshot. Not a fabrication release.** The editable source for the design studies is here, together with selected measured CAD results. The drivetrain code and default branch are not part of this change.

## Latest: lead paddle lift, still HOLD

Read [current status](transfer/REVIEW-STATUS.md) for the latest findings and runnable local comparison models.

## Start here

- `studies/foundation` — Astra's recovered assembly, shared inputs, and coordinate system.
- `studies/components` — chassis, yaw, hood, and motor subassemblies.
- `studies/lower` — floor pickup and paired upper/lower powered transfer banks.
- `studies/upper` — all-yaw receiver, powered wheels, hood inlet, and R93 removable keeper.
- `studies/astra_replay` — independent recheck of the R93 baseline. The working Codex session can be ahead of this snapshot.

The full-size collision studies were authored against the original fixture collection. Archived workbench paths are normalized in this copy. Generated caches, raw third-party STEP files, and private archive identifiers are not included. Full integrated replay requires restoring the matching fixture set. This is editable geometry code, not a clean-clone full-robot build. The local guide check below does run from this folder.

## Run the local exact-geometry check

In a Python 3.11 or 3.12 environment: `pip install -r requirements.txt`, then run `python replay_guide.py`. It reconstructs the R86 guide and R93 rail and keeper from text sources, tests the full 28 mm of travel by solid intersection, and writes two labelled **HOLD** BREP snapshots to a temporary directory. It does not replay interference against the rest of the robot or prove ball traction.

## Suggested Claude review

Start with `studies/upper/guide_mount/saddle93.py` and the matching JSON. Find and rank actual integration or service problems, with source locations and proposed tests. The biggest open gate is mounting the rail to real rotating-deck hardware and clearing it with the rest of the hood. Check keeper fasteners and tool access. Then trace both ball sizes from intake to the Rhino wheels at every usable turret yaw; distinguish sampled geometry from actual powered, loaded feed. No yaw indexing, no springs or surgical tubing, no opening the Pollen compression to insert the ball. Flag any extra machining, supports, difficult fasteners, or need to dismantle the shooter to clear a jam. Judge Pollen-down start packaging against 18 inches and keep the flower ramp separate from the intake.
