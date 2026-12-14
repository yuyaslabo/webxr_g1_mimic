> **Current user-tuned defaults (2026-12-10):** Arm Kd multiplier **1.5**, furniture opacity **1.0**, Walking safe clearance **0.20 m**, near escape step **0.40 m**, camera follow **ON** (smooth 0.20 s, offset +0.05 m), OU action-noise baseline **0.01**. Older notes below document historical values.

# MimicKit — MuJoCo WASM / Three policies / Newton-style Servo

**Preliminary browser integration of the updated Newton inference environment.**
The stable November 2026 MuJoCo WASM + STL visual edition is the starting point.

## What's included

- Three exported ONNX actors in `public/`: `location.onnx` (241D), `recovery.onnx` (237D), `furniture.onnx` (292D); all output 29D joint targets.
- Original Newton-style General Actuators, 240 Hz physics and 30 Hz policy, stable heading-local angular velocity observation correction.
- G1 training STL visuals (`public/meshes/`). Eight arm-joint servo gain/force settings updated to the **new ONNX-embedded MJCF**, without changing body shapes, mass or inertia.
- Automatic Walking/Recovery switching, with Recovery starting below root height 0.50 m and returning after 10 frames >=0.65 m; Furniture takes priority.
- Basic furniture turn / back-approach / enter / exit / stall-retry controller, root/head task errors and 7×7 absolute-Z heading-local heightmap. **This is an initial port, not yet byte-for-byte equivalent to Newton's full target planner.**
- Optional VaM Bridge: WebSocket `ws://127.0.0.1:8765`, MVR2 pose+31-body Z-contact support transmissions (legacy MVR1 remains available), ENV1 furniture pose input, VRH1 HMD/controllers, and VFC1 contact-error external force input. Height correction is computed only by the paired Python Bridge for the VaM UDP output.
- Pre-created compound furniture MJCF XML assets. **No UDP 9002 shape registration is needed.**

## Install/run

```powershell
npm install
npm run dev
```

`npm run dev` and `npm run build` run:

1. `create-furniture-manifest.mjs`: indexes available static furniture XML files.
2. `copy-ort-wasm.mjs`: copies the installed ONNX Runtime Web WASM/ES modules.
3. `copy-mujoco-wasm.mjs`: copies the MuJoCo WASM binary.

Open the Vite URL shown in the console. Use the updated `bridge/vam_python_bridge.py` and `bridge/vam_udp_sender_original.py` together; copy your existing Newton `g1_vam.calibration.json` to `bridge/`. Run the bridge separately from the Web app. Python dependencies: `numpy`, `scipy`, and `websockets` (no PyTorch required).

## Furniture asset registration — **static XML only**

Copy Newton's already registered collider XMLs to:

```text
public/furniture/atom_2167911.xml
public/furniture/atom_6060174.xml
public/furniture/atom_<ID>.xml
```

If `envbox_simplify_apply: true` in Newton's YAML, use the `__simplify_preview/atom_<ID>.xml` as the main file. Optionally copy the **original unsimplified XML** under `public/furniture/reference/atom_<ID>.xml`. This reproduces the original floor reference used by Newton `FurnitureGeometry` when simplified shapes have a different bottom.

**Restart `npm run dev` after adding/removing XML.** The startup script regenerates `public/furniture/manifest.json` with the available IDs. A missing Atom ID is intentionally ignored; no large substitute collision box is created.

Each XML must contain one `worldbody/body` with local `geom type="box"` entries (pos, half-size, WXYZ quaternion). Existing compound meshes are not supported. The Web loader converts each compound rigid furniture body into a **MuJoCo mocap body**, with the same box geoms, so its world pose can be updated without changing the humanoid's 36/35 generalized coordinates. This is kinematic/infinite-mass furniture rather than Newton's 10000 kg freely moving rigid body, so contact behavior may differ slightly.

When `ENV1` arrives (relay of UDP 9001), matching assets are updated in-place. Atom positions are converted from Unity to Newton coordinates; the configured Newton Z position offset is +0.02 m. This does not reapply the geometry's height scaling, which must already be reflected in the saved XML.

Furniture starts parked at Z=1000 m until an ENV1 pose for its Atom ID arrives. If not currently active in ENV1, it is parked. Furniture policy never activates unless a valid registered geometry AND fresh pose exist.

## UI

- **3 Policies / VaM Bridge**: policy information, registered furniture count, bridge status, manual `Enter nearest furniture`, `Exit furniture`, `Refresh head target`, HMD follow and freeze toggles.
- **G1 Appearance (STL)**: visual meshes and debug collider visibility.
- **Location target / Player direction**: non-VR test target and heading.
- **Simulation**: policy enable, active drives, gravity, time scale (default 0.5), physics 240 Hz and control 30 Hz.
- **Newton-style Servo / Recovery**: Kp/Kd/torque multipliers and action diagnostics.
- **VaM contact feedback**: external force toggles and gains.

## Important parity limitations (initial test version)

1. The Newton `furniture_inference.py` includes an elaborate sampled target pool, obstacle-aware exit search, and live target safety logic. The browser version implements the same broad phases and the correct 292D observation layout, but its target selection is simplified. This version is meant for validating basic policy switching / loading / contact first.
2. Newton's full HMD-target obstacle avoidance and rescue planner have **not** been replicated. Direct Grab and pointed-furniture manual locking are implemented in this revision, but their full Newton parity still needs in-VR testing.
3. Contact-dependent vertical output retarget correction is implemented in the updated paired Bridge using MVR2 body support Z. Its numerical equivalence to live Newton contacts still requires in-VaM testing.
4. No precise browser end-to-end runtime test was available in the packaging environment; JS syntax, ONNX metadata, XML structure and synthetic furniture heightmap checks passed.
5. Because furniture XML files were not included in the supplied archives, **the package initially contains no registered furniture**. Copy your pre-created XML files as described above before testing Furniture.

## Verification checklist

- Confirm `[ONNX] walking: 241D`, `[ONNX] recovery: 237D`, `[ONNX] furniture: 292D`.
- With Bridge disconnected, confirm manual walking + recovery by letting the agent fall.
- Add XML and restart Vite; confirm `[Furniture] registered atom=...` with nonzero `roots=...` in console.
- Start Bridge and VaM; confirm Bridge state connected, MVR1 transmission, ENV1 reception. The matching furniture should appear at the VaM pose.
- Use UI `Enter nearest furniture` to inspect furniture policy observation (292D), root/head goal markers and the 7×7 heightmap.
- Compare behavior against Newton before fine tuning action torque/obstacle avoidance.


## VRH1 / furniture exit corrections (2026-12-10)

- **VRH1 is tracking and trigger data, NOT an external-force command.** On the
  first valid HMD packet, freeze the existing walking target exactly once,
  following Newton's `_reset_tar` initial-target behavior. Use left double
  trigger to unfreeze. Invalid (zero-length) controller quaternions cannot
  synthesize double-trigger events.
- **Historical test setting (superseded):** VFC1 initially defaulted OFF
  during early VRH1 force-isolation testing. In the current build, VFC1 defaults
  **ON**, with a shorter GUI switch (`VaM Contact (VFC1)` -> `Apply VFC1`).
  VRH1 works independently and the VFC1 path requires fresh contact packets;
  no change to the Bridge packet format or to VFC1 Kp/Kd/force values.
- Furniture exits as soon as the root is outside the footprint with
  0.15m clearance; reaching the dynamically moved exit target is no longer
  required. All active furniture footprints are considered, matching the
  overall obstacle clearance intent. A 5s same-furniture cooldown avoids
  immediate re-entry. Recovery/Walking is selected by the existing router
  using the actual root height on the following policy tick.
- No contact-force-based height correction has been added.

## VR action lock + direct grab correction (2026-12-10)

This package fixes two missing/partial Newton inference behaviors without changing
ONNX, the robot MJCF, the Newton-style servos, or STL visuals.

**Left double trigger, pointing at furniture:** scans **all** occupied 0.025m
heightmap cells (not the decimated visual surface points), using the same narrow
0.5-degree horizontal pointing cone as Newton. A valid hit creates a safe
outside-of-furniture walking target near the chosen surface and freezes HMD
target-following. When the robot is still farther than 0.9m from the furniture,
the walking policy drives toward that approach target; it then turns and
approaches backward before Furniture takes over. The furniture status field
indicates `ENTRY LOCK` during this phase. If a selected object has no safe
outside approach target, the lock is rejected without canceling the current
mode. A downward left double trigger still performs exit/cancel or Follow/Stay.
On ordinary successful Furniture entry, the one-off manual target is cleared
so exit fallback cannot accidentally re-arm it.

**Direct Grab:** the VRH1 hand triggers now latch the closest of Newton's mapped
body IDs within 0.30m, on a rising trigger edge. Holding a trigger pulls that
body toward the tracked hand with Newton's YAML defaults Kp=1000, Kd=30 and
1000N maximum per hand. The grab force is contributed to MuJoCo's world-frame
`xfrc_applied` buffer alongside (but independently from) VFC1 contact forces.
Force is immediately removed upon trigger release, invalid hand pose, or after
150ms without valid packets. For safety, the first sample on connection must
show a released trigger before that hand is armed for grabbing; simply joining
with the trigger held will not generate force. `VR Direct Grab` GUI offers
an independent enable toggle, tunable gains and live held-body diagnostics.

**Known differences:** Newton's full obstacle-aware safe-target search has not
been reproduced, and the browser estimates grab-body linear velocity from
successive MuJoCo `xpos` frames. All 3 ONNX policies and the selected furniture
heightmap layout are unchanged. Contact-load retarget height compensation is
still excluded from this version.

Run the bundled `node tests/vr_grab_lock.mjs` to exercise the deterministic
point-selection, distant lock, grab-force, release and timeout tests without npm
packages. Browser/VR end-to-end behavior still requires local testing.

## VR targets, furniture transfer, grab defaults (2026-12-10)

- **Direct Grab defaults:** Kp **600**, maximum **500 N**, Kd 30 and 0.30 m radius; live GUI controls remain adjustable. VRH1 initial-release arming and the independent VFC1 safety toggle are unchanged.
- **Basic walking target (white marker):** while HMD tracking is active and the player is stationary, place the basic target **0.50 m in front of the HMD's yaw direction** (10° placement dead zone). With sustained HMD movement, use a target 0.50 m from the HMD toward the agent. Hysteresis thresholds 0.35/0.20 m/s and 0.12 s speed smoothing follow Newton's control logic. The first valid HMD packet still freezes the startup goal; left double trigger releases it.
- **Safe walking target (green marker):** a distinct marker shows the position actually supplied to the Walking actor. When registered furniture blocks the straight walking route, use a local root-centred search for an accessible non-overlapping waypoint (up to 2 m radius, 0.20 m clearance). Both the Walking observation and green marker use this same point. The white basic target remains visible so the discrepancy is observable. This is a deliberately smaller browser planner, **not a complete port** of Newton's rescue/route-corner algorithms; in particular, when starting inside the obstacle clearance shell the search may conservatively fall back to the root.
- **Furniture-to-furniture transfer:** left double-trigger while pointing at *another* registered furniture retains the selected Atom ID and near-side entry target, starts the *current* Furniture policy's exit phase, waits until clear of the occupied footprints, then returns control to Walking/Recovery and approaches the newly selected furniture. The status displays `old (EXIT -> next ENTRY LOCK)`. The queued destination is not consumed by an incidental active furniture policy.
- Tests: `node tests/vr_grab_lock.mjs` and `node tests/target_transfer.mjs`.
- Physics MJCF, STLs, ONNX (241/237/292), Servo and bridge packet formats are unchanged. Contact-load height retargeting remains out of scope.

## Newton furniture approach parity + diagnostics (2026-12-10)

This build compares the actual Newton `FurnitureInference` implementation and the
Web controller, and shows the **actual Walking observation command**, not just
an approximate world-space waypoint.

### Visuals (Furniture approach / Newton observation GUI)

- **White sphere / white arrow:** frozen *basic* target from left-hand furniture
  pointing, with a line-of-sight arrow from the G1 root to the basic target.
- **Green sphere:** effective Walking target, including the unmodified safe
  target during normal walking and the raw override target during TURN/APPROACH.
- **Amber ring / line:** the temporary policy target while TURNING / APPROACHING.
  During TURNING the ring follows the white/basic target (not the Root), and the cyan arrow continues to show the furniture-facing override.
- **Cyan arrow:** commanded world-facing direction, which is converted to
  heading-local XY and passed as the last two elements of the Walking observation.
- **Blue/red small spheres:** existing Furniture root/head targets.

The GUI shows phase, selected furniture, basic target coordinates and distance,
nearest furniture distance, turn error angle, local position error, local player
facing direction and whether a Newton-style raw observation override is active.

### Sequence parity fixes

1. On pointing, use the virtual pointed cell as the *player* and initialize the
   frozen white basic target at **0.50m** toward the controller, with a local
   collision-free fallback if unavailable. Previously the Web target preferred
   **0.15m**, differing from Newton.
2. Wait for the G1 root to be **within 0.30m** of the frozen basic target before
   starting a manually selected furniture's TURNING sequence (and require
   vicinity within **0.90m**). Actual root intrusion overrides the entry gate.
3. Never start TURNING until the Recovery policy has completed; no premature
   Furniture activation merely because the root is under **0.45m** away.
4. Choose the away facing vector based on the nearest *eligible furniture root*
   rather than a nearest collider point. Eligible root pooling is still
   approximated in the Web preprocessor (see caveat below).
5. TURNING injects last-four raw Walking observations `[0, 0, away_local_x,
   away_local_y]`; APPROACHING injects heading-local displacement toward the
   **nearest full-resolution occupied cell**, stopping at **0.10m**, and the same
   away direction. No SafeTargetPlanner may redirect that explicit command.
6. Switch to Furniture at distance <= **0.45m** or when the root enters a
   registered furniture footprint, with root intrusion taking priority even
   during an incomplete turn. Existing transfer / exit behaviour is preserved.

### Scope / known remaining differences

- Newton builds a dense clearance-validated **root/head pair pool** and may
  bypass its target inset for a high step. The Web asset preprocessor and
  target-pair selector still use a cheaper approximation. This can change
  the chosen turn direction and root/head targets on certain furniture.
- The full Newton HMD rear semicircle, obstacle/rescue/smoothing algorithm is
  not replicated; the manual lock's white basic target starts at the Newton
  nominal 0.5m and uses a smaller local fallback planner.
- As before, contact-force-based height retargeting is out of scope.
- Browser interactive/physical tests have not been run in the artifact runtime;
  Node.js state-machine tests and JS syntax checks have been run instead.

Tests:

```powershell
node tests/newton_approach_parity.mjs
node tests/target_transfer.mjs
node tests/vr_grab_lock.mjs
```

## Newton location safety / rescue parity update (2026-12-10)

This revision ports the HMD location target and green Walking safety target
from `mimickit/envs/task_location_env_vam.py` and its inference YAML.
**The Furniture TURN/APPROACH raw 4D observation override remains higher priority:**
these phases bypass ordinary location navigation, as in Newton.

- WHITE basic HMD target: if the nominal forward position is inside a registered
  furniture collider or the HMD-local rear semicircle, contract along the
  same facing ray from 0.50m to 0.20m before searching a 1.50m HMD-centred
  annulus (5-degree angular ordering). HMD-moving mode preserves the
  agent-facing desired point and uses the annulus only if occupied.
- GREEN Walking safety target: actual complex Box geometry projected into
  XY convex polygons, with root-Z overlap check (+0.70m/-0.80m), and clearance
  0.20m. Supports tilted furniture; the furniture policy's upright-only
  eligibility restriction does NOT apply to navigation collision checks.
- Exact inference YAML radius overrides: agent-local search 1.20m, clear LOS
  lookahead 2.00m, nearest-visible candidate grid step 0.10m. Candidate
  paths use polygon-aware clearance checks, not an occupancy-only endpoint.
- When the root begins **inside clearance but outside an actual collider**,
  a special 0.05m-sampled outward ray can be accepted only if clearance
  increases monotonically and full clearance is eventually recovered.
  Moving through an actual solid collider remains prohibited. The previous
  safe target is retained only if it is still reachable; otherwise the planner
  falls back to root.
- Rescue: detect 1.5s of stalled progress (0.12m position / 0.35m desired
  displacement thresholds), then attempt stable-side wide-wall following or
  a corner visibility graph with 0.60m lookahead and 0.35s route cache.
- Newton-style green target smoothing: 0.25s exponential response with max
  speed 1.0m/s, collision-safe interpolation and no near-root rescue stall.
  The HMD-local 0.40m **rear semicircle** only applies while HMD tracking
  is live, not while the basic target is frozen.
- Read-only GUI folder `Walking safe target / Newton` shows the actual green
  target position, current planner mode and nearby obstacle polygon count.

**Known differences / limits:** Robot/VR tracking timebase, browser
MuJoCo contacts and the simplified Furniture Root/Head target search are not
identical to Newton. JS convex hull/path operations are independent translations
rather than line-for-line PyTorch/NumPy arithmetic, so floating-point threshold
and equally-scored waypoint tie choices may differ. Browser/VR end-to-end
replay and performance on crowded furniture scenes still require testing.
Contact-load retarget height compensation remains excluded.

Run `node tests/newton_safe_navigation.mjs` to exercise deterministic
location safety regression cases without npm dependencies.

## Walking clearance 0.40m / incidental root intrusion (2026-12-10)

- `SafeTargetPlanner.clearance = 0.40 m` (formerly 0.20 m). Both white HMD basic target obstacle checks and green Walking safe-target pathfinding use this clearance. The GUI reports 0.40 m.
- Preserve Newton's HMD rear half-circle construction for clearance equal to its 0.40 m nominal radius by using a tiny positive core radius rather than zero-length geometry.
- While a pointed `ENTRY LOCK` is pending, turning or approaching furniture A, if the **root physically enters the XY occupied footprint** of any registered furniture B, the B Furniture policy takes immediate priority even if B was not selected. A mere near-miss or penetration of the *0.40m Walking safety clearance* does not trigger Furniture policy.
- When B differs from locked A, run B's Furniture policy with the exit target (`EXITING incidental`), retaining A's locked ID and frozen basic target. On exit completion, resume approaching A through Walking/Recovery. This matches the intent of Newton's `FurnitureInference` incidental-intrusion behavior. When the intrusion is into A, transition directly to its active Furniture policy.
- Furniture-policy exit completion clearance stays at 0.15 m; the new 0.40 m applies to Walking obstacle avoidance, not to the Furniture exit tolerance.
- No changes to ONNX, MJCF, STLs, servo, VR, grab, or VFC1 physics.


## Newton furniture-approach thresholds / Walking clearance 0.30m (2026-12-10)

The Newton reference used for this build (`mimickit/data/agents/amp_g1_vam_agent.yaml`,
`mimickit/envs/furniture_inference.py`) defines **two independent entry gates**:

- `furniture_enter_distance: 0.90`: root must be no more than **0.90m from the nearest occupied furniture cell** (often described loosely as “about 1m”).
- `furniture_enter_basic_target_distance: 0.30`: for manual left-trigger entry lock, root must **also** be within 0.30m of the locked white/basic target before TURNING starts.

Web `FurnitureController` uses `near = .90`, `basicGate = .30` (unchanged).
Sequence: **ENTRY LOCK / PENDING** (walk toward white goal) → **TURNING**
(local XY target points to the visible white/basic goal, facing away from eligible furniture surface) → **APPROACHING**
(only after turning within `40°`; continuously update a backward walking goal toward
the nearest *occupied* furniture cell, stopping at `0.10m` separation) → **Furniture**
(once distance reaches `0.45m`, or on actual root footprint intrusion).
The orange temporary walking-goal marker follows the white basic target during TURNING,
and becomes the backwards approach goal after TURN COMPLETE. The blue arrow is the
walking policy's requested facing direction. The white manual basic target remains
frozen through TURN/APPROACH.

**Current Walking obstacle clearance is 0.30m**, revised from 0.40m in the preceding
release. This applies to white/basic goal avoidance, green/safe goal and Rescue.
The Newton HMD rear-semicircle **total radius remains 0.40m**; its raw geometry
core consequently adapts to `0.40 - 0.30 = 0.10m` before clearance expansion.
Furniture-specific exit completion remains 0.15m, and the backward approach
separation remains 0.10m. No policy, servo or furniture-shape parameters changed.

Verification: `node tests/newton_approach_parity.mjs`,
`node tests/newton_approach_threshold.mjs`,
`node tests/clearance20_intrusion.mjs`,
`node tests/newton_safe_navigation.mjs`.

## White/basic target clearance (2026-12-10)

- Manual furniture lock white/basic target validates against **0.20 m furniture clearance**, matching Newton `tar_avoid_clearance` default. Previously it used 0.12 m.
- Walking safe-target clearance remains **0.30 m**, and furniture exit clearance remains 0.15 m.
- No changes to the pointed-furniture nominal 0.50 m offset, fallback target search, approach phase thresholds, ONNX or physics.


### Furniture stall retry / automatic reapproach (2026-12-10)

When Furniture is active, the root is outside the selected occupied footprint,
and the root remains nearly stationary for 1.0 s (Z range <=0.03 m and
XY range <=0.03 m), the browser starts a Newton-style **STALL RETRY** instead
of remaining stuck in the Furniture policy. The root-to-target height difference
is **not** an admission condition: a goal at, near, above, or below the root can
all trigger retry if the stall is otherwise valid. Target Z changes continue to
restart the stall timer.

The **same Furniture policy** first pursues a generated exit pair. For this
automatic retry only, exit completes once the root is outside all registered
furniture at 0.15 m clearance **and** within 0.15 m XY of its exit waypoint.
Then the controller returns to walking/recovery with a pending entry to the
original furniture, and re-runs TURN -> APPROACH -> FURNITURE (no 5-second cooldown).
The regular manual exit and transfer-to-other-furniture paths are unchanged.
A newly pointed selection cancels the pending automatic retry.

Diagnostics: `[Furniture] STALL RETRY atom=...; EXITING ...` followed by
`[Furniture] STALL RETRY atom=...; EXIT COMPLETE -> immediate REAPPROACH`.

This adds an XY-motion guard beyond Newton's original Z-only stall window to
avoid interrupting legitimate horizontal movement. It does not add contact-load
height compensation.


### Furniture EXIT root/head goals: forward-first / high-backrest avoidance (2026-12-10)

`src/furniture_controller.js` now aligns the exit goal search with Newton's
`FurnitureInference._find_exit_pair` priority: try the **agent's current heading**
within +/-45 degrees before searching the full 360 degrees. The previous Web
implementation used the direction away from the furniture centre, which could
point sideways/backward even when the agent's forward path was clear.

- For each heading ray, evaluate the registered furniture's heightmap along
  the **entire path** (0.5 heightmap-cell increments), not only the endpoint.
- A surface >= support height + **0.15 m** blocks that ray beyond the first
  intersection (e.g., high backrests). Then a side or rear exit can be used.
- The exit root and head goals share the same chosen XY position, preserving
  the original target heights **root Z=0.75 m** and **head Z=1.20 m**.
- Exit waypoint candidates must clear the selected furniture footprint by
  **0.60 m**; completion is still **0.15 m**, and Stall Retry still requires
  reaching the temporary exit waypoint. Other furniture is also excluded.
- A new pointed furniture selection during active Furniture mode uses the
  actual most recently observed root heading, rather than the old hardcoded
  heading=0. The exit-stall fallback may extend the target distance without
  replacing an existing target by a null result.
- Small Web-specific deviation for severe physics penetration: if root Z is
  already **below** its current intersecting furniture top, use that existing
  surface as the ray height baseline. This avoids rejecting all directions
  from the first sample, while still rejecting newly higher backrest surfaces.

No changes to 3 ONNX policies, Walking safety clearance (0.30 m), white
manual-target clearance (0.20 m), G1 STL, General Servo, Grab or VFC1.
No contact-load height compensation is included.

Verify with `node tests/furniture_exit_forward_highstep.mjs` and the existing
`tests/*.mjs` regressions. Browser / VR end-to-end validation is still needed.

## December 10, 2026 — Furniture exit fallback + Walking Rescue target stability

- **Furniture exit stall extension:** `FurnitureController.exitExtraDistance = 1.50` metres (formerly 0.20 m). After `exitStallTime = 1.0` s with negligible root movement, the next exit waypoint is searched at least 1.5 m farther away than the current waypoint. Keep the previous exit waypoint if no farther collision-free waypoint is found. The configured exit **clearance is unchanged**; this extension is a *travel-distance* parameter, not a new furniture clearance band.
- **Walking Rescue latch:** Once the 1.5-second stall detector activates a Rescue, a clear local 2 m lookahead does not by itself cancel the detour. Release the detour when the full path to the original desired target becomes collision-free (or the desired goal becomes sufficiently close). This avoids the green target immediately snapping back toward the agent halfway through a detour.
- **Brief replanner failures:** If the rescue route planner temporarily finds no alternative waypoint, keep its previous waypoint as long as that waypoint is still reachable, outside the clearance zones and more than 0.30 m from the root. Otherwise return to the existing conservative candidate selection—never fabricate a route through solid furniture.
- Walking clearance **0.30 m**, white furniture-lock target clearance **0.20 m**, furniture exit completion clearance **0.15 m**, the original recovery and approach policies, and VR/Grab/Contact processing have not been changed.
- Added `tests/exit_extension_rescue_stability.mjs` for the extended retreat, unreachable farther retreat, full-path Rescue latch, momentary route-failure persistence, and proper return to direct tracking.

This release is statically and unit-tested but has **not** been verified in a physical browser/VR session.

## December 10, 2026 — Direct-route correction, near-furniture nudge and exit +1.25m

- **Direct visibility wins over a cached detour:** when the original white
  Walking target is reachable by a full, clearance-validated straight path,
  discard the active Rescue corner/wall route. On this transition, use the
  directly validated target immediately rather than slowly blending from the
  previous lateral waypoint. This prevents an unnecessary residual loop.
- **Near-furniture root escape:** when Walking navigation returns a target
  nearer than 0.22m to the root (e.g. `ROOT FALLBACK` / `GRID` / `PREVIOUS`),
  the desired destination is at least 0.35m away, and the root is within
  0.15m of the 0.30m furniture clearance shell, try a 0.20m waypoint pointing
  away from the nearest real furniture footprint. The short waypoint may
  remain inside the clearance *shell*, but every sample must avoid the solid
  footprint and must not decrease separation from a collider. This allows
  successive outward steps even when the ordinary grid cannot start because
  the root already violates clearance. The mode is `NEAR ESCAPE`, shown by the
  existing green target and the safe-navigation GUI. If the root is within
  any solid collider, preserve the conservative `ROOT FALLBACK` behavior.
- **Moving furniture freshness:** the furniture pose snapshot used for
  collision checks is now cached for 0.10s instead of 0.50s, reducing brief
  incorrect detours after a synchronized furniture movement.
- **Furniture-policy exit stall extension:** changed from 1.50m to **1.25m**
  beyond the current retreat waypoint. This is *not* a change to the
  collision clearance. The stall threshold remains 1.0s.
- **Unchanged:** Walking clearance 0.30m; pointed white-target clearance
  0.20m; Furniture exit-clearance completion 0.15m; existing Walking,
  Recovery, Furniture ONNX models; MuJoCo G1 rig; servo; VRH1 / VFC1 / Grab.

Test the new cases with `node tests/direct_route_near_escape125.mjs`, then run
all scripts under `tests/`. Browser VR behavior must still be checked in the
user environment.


## Furniture STALL RETRY exit-completion revision (2026-12-10)

Previously, automatic **stalled-approach** retries kept the Furniture policy
active until the root reached within 0.15 m of the possibly distant exit
waypoint. The ordinary exit-stall fallback could extend that waypoint by
1.25 m repeatedly, making the agent travel unnecessarily far before returning
to Walking/Recovery.

The **automatic stall retry only** now completes when:

1. Root is outside **all** registered furniture footprints with the existing
   Furniture exit clearance of **0.15 m**; and
2. Root has traveled at least **0.20 m** in the original valid exit direction,
   measured from the moment the stall retry began.

It does **not** need to reach the farther Root/Head exit waypoint. During
automatic stall retry, a stalled exit no longer grows the waypoint by 1.25 m.
After completion, the same furniture lock is preserved and the standard
Walking/Recovery -> approach sequence resumes. This shorter completion rule
is an intentional Web behavior adjustment relative to the provided Newton
`furniture_stall_exit_tolerance` rule, based on in-browser testing feedback.

The 1.25 m extension for ordinary manual/transfer exits and the existing
Walking clearance of 0.30 m and white-target clearance of 0.20 m are unchanged.
No ONNX, MJCF, servo, grab, or VFC1 processing was changed.


## 2026-12-10 — Contact-load-based whole-body HEIGHT correction (trial implementation)

**What changes:** A 30 Hz browser MVR2 frame includes the same 31-body positions (XYZ),
31-body orientations (WXYZ) and 29 DOF positions as MVR1, plus **31 nonnegative
world-Z contact support forces**. The new packet is 1116 bytes rather than 992 bytes.
The updated Python Bridge accepts both MVR1 and MVR2 and uses the original Newton
`VaMUDPMixin` contact-weighted whole-body output-height offset. The final UDP
9998 packet is **unchanged** (19 CP × 7 floats); VRH1, ENV1 and VFC1 are unchanged.
The correction is applied to output CP heights *after* local leg/arm scaling; it
never modifies MuJoCo qpos, physics, observations, policy, servo, or contact forces.

The browser evaluates `mj_rnePostConstraint` at the 30 Hz send tick and reads
`data.cfrc_ext` (torqueXYZ, forceXYZ, world frame). It subtracts each body's
`xfrc_applied` (forceXYZ) so the user's external VR Grab / VFC1 pushes cannot
be mistaken for passive contact support. Positive world Z is retained; X/Y and
negative Z are ignored. Zero-force or old MVR1 frames use the legacy min-height
correction; MVR2 support values are never invented.

**Bridge setup**

1. Copy your existing **actual** Newton `g1_vam.calibration.json` into `bridge/`
   (the calibration file is user-specific and is not bundled).
2. Keep `vam_python_bridge.py`, `vam_udp_sender_original.py` and `bridge_config.json`
   from this package in the same folder. Replace the *running* old Bridge script;
   simply updating the Web page without updating the Bridge will reject MVR2.
   If using a frozen `.exe`, it must be rebuilt with this updated script.
3. Run `python vam_python_bridge.py` inside that folder, start VaM and the Web app.
4. Check the browser UI **VaM height correction (Bridge output only)** for
   `MVR2 (Z support)` and a non-zero `World-Z support (N)` when standing.
   Every 5 seconds the Bridge logs `MVR2=...`, `support_Z=...N` and
   `VaM_height_offset=...m`.

**Configuration** in `bridge/bridge_config.json`:

```json
{
  "udp_host": "127.0.0.1",
  "calibration_file": "g1_vam.calibration.json",
  "vam_leg_scale": 1.45,
  "vam_contact_height_enabled": true,
  "vam_height_tau": 0.40,
  "vam_height_support_force": 20.0
}
```

`vam_contact_height_enabled: false` disables the **contact-dependent** blend and
restores the legacy minimum-height offset (useful A/B check);
`vam_height_tau` is the height output low-pass time constant in seconds,
`vam_height_support_force` is the sum of positive Z support, in Newtons, needed
for full confidence. All three are independently configurable; changes require
restarting the Python Bridge. The original bridge UDP host / leg scale still work.

**Limitations:** MuJoCo `cfrc_ext` is net external wrench, so it may also contain
other constraint forces besides contacts. Direct hand/contact feedback forces
are explicitly subtracted, but browser MuJoCo and Newton contact estimates
may differ. This is a trial implementation; standing on furniture and smooth
seated motion need actual VaM comparison. If the browser WASM binding lacks
`mj_rnePostConstraint` or the expected arrays, it warns once and gracefully
falls back to legacy MVR1 (no contact support). **Do not interpret a zero
MVR2 support signal as successful height correction.**

Local tests (no browser physical validation):

```bash
node tests/contact_height_support.mjs
python tests/test_bridge_contact_height.py
```


## December 10, 2026 — Final GUI / noise / VFC1 defaults

- **VFC1 contact feedback now starts enabled.** Only fresh valid VFC1 packets
  (within 150ms) produce forces; VRH1 poses do not produce VFC1 forces. GUI:
  `VaM Contact (VFC1)` -> `Apply VFC1` can still disable this path.
- UI folders are shortened to `VR Grab`, `VaM Contact (VFC1)`, and
  `VaM Height (Bridge)` to avoid overlapping text on small screens.
- Added `Action Noise (OU)` folder for all three policies: `Enabled`,
  `StdDev` (0–0.1000 in **normalized action units**), and `Corr. ms`
  (0–1000ms). The current app configures a baseline `StdDev=0.01`
  (`PolicyRouter` library fallback remains `0.0025`), with `Corr. ms=180`;
  `0.025` can be selected for the earlier stronger Web OU
  setting. Noise is added before baked ONNX action unnormalization using
  each action's `a_std`. Switching noise OFF clears its OU state. The noise
  time step follows the selected policy control interval.
- `FurnitureController.exitExtraDistance = 1.15 m` (ordinary stalled exit
  extension; automatic stall-retry still suppresses extension).
- `SafeTargetPlanner.nearEscapeStep = 0.40 m` (short waypoint distance from
  the current Root, not an obstacle clearance distance).
- Walking clearance stays 0.30m and furniture-lock white-target clearance
  stays 0.20m. MVR1/MVR2 Bridge and VaM UDP packet formats are unchanged.


## Offline auto-demo — Bridge disconnected

When no WebSocket Bridge is connected, **Offline Demo** starts automatically (GUI: `Offline Demo > Auto when offline`, initially ON). It uses only the pre-registered `public/furniture/atom_<ID>.xml` assets; the demonstration does **not** create substitute furniture or use UDP 9002. Add XML files and restart `npm run dev` to regenerate the manifest.

- At demo start, each registered compound-box furniture is placed at a **random location on a 3.0 m XY grid** around the initial robot position, with randomized upright yaw. Large furniture is assigned non-overlapping grid cells. Each XML collider is grounded using its precomputed bottom height; the original robot MJCF, servo and policy observations remain unchanged.
- The initial target is randomly selected from the closest occupied grid ring. On subsequent selections, the next Atom is randomly chosen from furniture occupying any of the **8 directly neighboring 3m grid cells**, including diagonals (not an arbitrary distant object). The grid placement preferentially forms a connected 8-neighbor cluster. If no neighboring asset has a valid safe approach point (e.g., an oversized XML, blocked approach, or just one registered furniture), the demo falls back to the nearest selectable grid cell instead of stalling. The ordinary Newton-style pointing-lock approach controller is reused with a safe near-side white target: `PENDING → TURNING → APPROACHING → FURNITURE`, including its existing fall/recovery and exit safeguards. GUI shows the currently selected Atom.
- The countdown starts when the **selected furniture's Furniture policy (`stage=active`, matching Atom ID) first becomes active**, even if the Root never enters the furniture footprint. It defaults to **15 real seconds** and can be adjusted while running in `Offline Demo > Furniture time (s)` (1–120 s). The timer does not reset if the Root subsequently leaves the footprint or the controller temporarily changes phase. On expiry, a *different neighboring* registered furniture is randomly selected when possible; normal Furniture exit/transfer handles switching. With a single valid object, that object is reselected. A policy activation on an *incidental other furniture* does not start the selected target's timer.
- On **Bridge WebSocket connection**, the demo stops, clears its random furniture positions and automatic lock, and waits for real `ENV1` furniture poses. A first live `ENV1` packet arriving between simulation ticks also stops the demo *before* applying the live positions. When the Bridge disconnects again, the demo starts afresh. Disabling `Auto when offline` parks all demo furniture and restores manual operation without a Bridge.
- With no suitable XML or no climbable target pool, the GUI displays `No furniture XML` or `No climbable furniture` instead of fabricating assets. Existing VRH1, VFC1, MVR1/MVR2 and Bridge retarget behavior are unchanged; no additional network protocol is required.

Run `node tests/offline_furniture_demo.mjs` to verify grid placement, target choice, policy-start-timed dwell, handoff, reset, and empty-asset behavior. Browser rendering and physical furniture traversal still require testing in the target browser.

## Offline Demo Walking direction (2026-12-10)

When `Offline Demo` is active, the **ordinary Walking** observation's final
`player_direction_xy2` is built from the current Root to the **white/basic**
location target (`targetXY`), normalized in the agent heading frame. The GUI's
`Player direction` angle/distance is not consulted or overwritten during the
demo. The direction indicator follows the same white target. When the Root
reaches the target exactly, the robot's current heading is used as a stable
fallback. **Furniture TURNING/APPROACHING** continues to inject its existing
Newton-local 4D `walkingOverride` without modification. With demo disabled
or Bridge connected, the original HMD/GUI direction rules remain unchanged.


## Offline Demo — adjacent 3m grid selection (2026-12-10)

- Stores the integer grid `(ix, iy)` assigned to each registered furniture.
- On each 15s Furniture-policy timer expiry, randomly chooses a valid target
  with `max(abs(dx), abs(dy)) == 1`: the four side and four diagonal cells.
- Demo placements preferentially occupy a connected 8-neighbor group while
  maintaining random layout, random upright yaw, and nonoverlapping geometry.
- First selection uses a random closest occupied ring around the initial Root.
- If no neighbor offers a valid safe approach (for example, due to oversized
  furniture or sparse registered assets), chooses the closest available grid
  cell as a last-resort fallback; the console labels that choice.
- Bridge-connected mode, 15s GUI timer, walking direction, furniture transfer
  and all other policy behavior are unchanged.

Test: `node tests/offline_demo_adjacent_grid.mjs`.

### Offline demo head target elevation

While **Offline Demo** is active, the initial Head target selected when the
Furniture policy starts uses randomized elevation candidates across **0–90°**.
Candidates whose Root-to-Head segment intersects furniture are rejected, so
the actually selected angle depends on the registered XML geometry. The console
reports `[Demo] Furniture head elevation=... deg`. When the Bridge connects,
the original **60° / 72.5° / 85°** candidates are restored automatically.
Manual/VR Head target refresh still uses the original maximum-elevation rule.
This does not change Walking targets, turn/backward approach or other policies.

## Camera Follow (2026-12-10)

The `Camera` GUI folder includes **Follow agent** (default ON), **Follow smooth (s)**
(default 0.20 s) and **Target height (m)** (default +0.05 m relative to pelvis).
This feature follows the simulated G1 root in world XYZ, independent of Offline
Demo, VaM Bridge, HMD or policy mode. It moves both `OrbitControls.target` and
`camera.position` by the same smoothed displacement so mouse orbit / zoom work
normally while tracking. Switching OFF leaves the camera where it is. The change
is purely visual and does not affect physics, inference or Bridge packets.


## Furniture TURNING: use the white/basic position target

The green safe-target marker and amber approach ring are both derived from
`FurnitureController.walkingOverride`, which is also injected into the final
four raw Walking observation elements before ONNX normalization. Earlier
builds set the TURNING position error to `[0, 0]` and the markers followed the
robot's feet. In this build TURNING instead computes the heading-local
position error **Root → white/basic target**, using the same `basicXY` shown
by the white marker, while retaining the **furniture-away facing direction**.
The `APPROACHING` backward-location target, active Furniture policy, recovery,
all physical control, and Bridge interactions remain unchanged. This is a
requested deviation from the original Newton TURNING `[0,0]` position target.

## Arm Kd adjustment (script only)

In `src/main.js`, edit `ARM_KD_SCALE = 1.5` (set to `1.0` for original damping).
This changes the Kd of all 14 joints in both arms: shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw.
The hip, knee, ankle and waist gains are unaffected. The existing global GUI `Kd x` still multiplies all joints.
No modification to `public/joint_pd.json`, ONNX or the bridge is needed.

## User tuning defaults (2026-12-10, current)

These overrides supersede the earlier historical defaults described above:

- `src/main.js`: `ARM_KD_SCALE = 1.5` for all 14 shoulder/elbow/wrist joints, both arms.
- `src/main.js`: furniture visualization material `opacity: 1.0` (fully opaque).
- `src/target_navigation.js`: `SafeTargetPlanner.clearance = 0.20 m` for Walking safe-target and obstacle avoidance. (Furniture lock white-target clearance remains independently at 0.20 m.)
- `src/target_navigation.js`: `SafeTargetPlanner.nearEscapeStep = 0.40 m` (already 0.40 m; retained).
- `src/main.js`: `cameraFollow = {enabled: true, smoothTime: 0.20, heightOffset: 0.05}`.

These settings do not alter the ONNX policies, Bridge protocol, geometry, or servo Kp.

## Historical: Recovery stall temporary OU noise fallback (2026-12-10, superseded)

When the Recovery policy is active and the root position (within 7 cm) and root
rotation (within 20 degrees) do not make progress for **2 seconds**, the policy
uses temporary **OU StdDev 0.04** for up to **2.5 seconds**. It returns to the
normal **StdDev 0.01** (or the current GUI `Action Noise (OU) > StdDev` value)
when root displacement exceeds 12 cm, rotation exceeds 30 degrees, the boost
expires, or the policy changes. A 2-second cooldown prevents constant boosting.

The GUI baseline is **not overwritten** by fallback. OU state is reset when
leaving boost, preventing residual high noise from affecting Walking/Furniture.
The global `Action Noise (OU) > Enabled` toggle also disables fallback.
Tune thresholds and durations in `src/main.js` (`recoveryNoiseFallback`),
and change the detection implementation in `src/recovery_stall_noise.js`.
The servo/observations/policy ONNX/furniture controller are unchanged.

## Progressive Recovery / Furniture EXIT noise fallback (2026-12-11, current)

- The ordinary **Action Noise (OU) StdDev** is **0.01** by default and can still be
  changed from the GUI. **Walking, Furniture ACTIVE, TURN and APPROACH do not receive a boost.**
- Recovery: when root position stays within **0.07 m** and root rotation within
  **20 degrees** for **2.0 s**, start a continuous linear OU noise ramp.
- Furniture EXIT (manual exit, transfer exit, or stall-retry exit): the same
  stationary checks trigger after **1.0 s**. Only the EXIT phase is eligible.
- From the moment a stall is detected, noise increases from the current GUI
  baseline toward **0.08 over 5.0 s**. For a baseline of **0.01**, the values
  are 0.01 at activation, 0.024 after 1 s, 0.045 after 2.5 s, and 0.08 after 5 s.
  An ongoing stall holds at 0.08; there is no fixed 2.5 s cutoff.
- When the root moves **0.12 m** or rotates **30 degrees** relative to boost
  onset, or when the policy leaves Recovery/Furniture EXIT, immediately
  restore the GUI baseline and reset OU state. A **2 s cooldown** suppresses
  immediate reactivation after movement. This uses actual wall-clock elapsed
  time on policy updates, not number of simulation frames.
- For an ordinary stalled furniture EXIT, the root **and head** target XY are
  re-planned another **1.0 m** away every **1.0 s** of no XY progress (formerly
  1.15 m). If geometry disallows the next target, preserve the last safe pair.
  The short automatic stall-retry escape retains its existing **0.20 m**
  outward-travel completion rule, without repeated target extensions.
- Settings: `src/main.js` (`stallNoiseFallback`),
  `src/recovery_stall_noise.js` (progressive ramp), and
  `src/furniture_controller.js` (`exitExtraDistance=1.0`).
- The right `MimicKit / MuJoCo` panel starts collapsed (`gui.close()`) and
  can still be opened with the title bar. No other policy or bridge behavior
  was modified.
