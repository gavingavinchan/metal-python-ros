# Metal Arm control-stack development plan

A staged, gated plan to take the 6+1-DOF Metal Arm (six revolute joints plus gripper,
seven actuators on the bus) from per-joint (effectively SISO) impedance control to a
coordinated, multi-joint (MIMO) control stack by adding model-based torque feedforward.
This document is self-contained: a robotics engineer with only this repository should
be able to execute it.

**Joint numbering:** `Ji` is the i-th revolute joint counting from the base. J1 =
base yaw, J2 = shoulder pitch, J3/J4 = the elbow/forearm pair where the coupling
problem below lives, J5–J6 = wrist, J7 = gripper. All angles are motor/joint space
unless stated.

---

## 1. Problem statement

Each actuator runs a closed, on-motor impedance loop ("MIT-style" command frame):
one 8-byte CAN frame per motor per tick carries five bit-packed fields and the motor
firmware closes the loop locally at kHz-class rate with a **fixed** law

```
tau_motor_i = Kp_i * (p_des_i - p_i) + Kd_i * (v_des_i - v_i) + tau_ff_i
```

| Field  | Width  | Range         | Notes |
|--------|--------|---------------|-------|
| p_des  | 16 bit | ±12.5 rad     | position setpoint |
| v_des  | 12 bit | ±v_max        | velocity setpoint (feedforward; firmware honors it) |
| Kp     | 12 bit | 0 … 500       | decoded against a hardwired range |
| Kd     | 12 bit | 0 … 5         | **decoded against a hardwired [0, 5] range — this is a protocol ceiling, not a tuning ceiling** |
| tau_ff | 12 bit | ±T_max        | feedforward torque — the only channel that can carry cross-joint information |

The frame is full (64 bits). `Kp`/`Kd` travel with every frame; the firmware PD sees
**only its own motor's** `p`, `v`, so it physically cannot react to the motion of other
joints.

Symptoms and constraints measured on hardware:

- **J4 → J3 cross-coupling.** Commanding J4 visibly drags J3. Mechanism: J4's
  acceleration exerts reaction torque on J3 through the off-diagonal inertia term
  `M_34(q)`, plus Coriolis and a gravity vector that shifts as geometry changes. J3's
  local PD only sees its own position error and yields under the disturbance.
- **No gain headroom.** J2 is already at the protocol maxima `Kp=500`, `Kd=5`. "Stiffen
  it" is a dead end. Feedforward is the only remaining headroom.
- **J2 overshoot.** ~4.6° past the stop on a fast stroke, ~1.3 Hz recovery. `Kd` is
  hardware-capped at 5, so PD tuning cannot dissipate the overshoot energy.
- **60 Hz staircase commands.** In the teleop/record path the camera/policy loop *is*
  the motor loop (60 Hz teleop, 30 Hz record). There is no servo thread and no
  interpolation, so targets arrive as a coarse staircase and per-step safety limits
  silently change physical behavior when the frame rate changes.
- **Transport latency (historical, fixed).** ~150 ms teleop lag was traced to
  serial-over-CAN (slcan) TX buffering, not firmware or gains; the fix was SocketCAN
  via `slcand`. After the fix, J1 tracks a ±40°/3 s sine at **0.63° RMS / 17 ms lag /
  ~0 overshoot** (was 9.8° RMS / 151 ms). Velocity feedforward is real and load-bearing
  (0.63° vs 2.1° RMS without it).
- **Torque telemetry is unusable.** The reported joint torque has wrong sign/scale —
  never use it for analysis. The `tau_ff` **command** field is a separate path and is
  **unverified** on this firmware (it was only ever exercised through the old 150 ms
  transport, inconclusively). Gate 1 exists to close this.
- **CAN bandwidth caps ambition.** Classic CAN at 1 Mbps, 7 motors. The current
  request/reply pattern is ≈ 28 frames per tick, which makes 200 Hz already heavy;
  a command+reply-only pattern halves it to ≈ 14 frames and raises the practical
  ceiling toward ~400 Hz. Measure before choosing any rate above 200 Hz.

**The question this plan answers:** how to make the arm behave as a coordinated MIMO
system — killing the J4→J3 coupling — given that the inner loop is closed, fixed, and
out of gain headroom.

---

## 2. Architecture decision and rationale

**Keep the on-motor impedance loop as the fast inner loop. Make the system MIMO by
adding model-based torque feedforward, computed on the host from the full arm state.**

```
tau_ff      = sat[ M(q) * qdd_des + C(q, qd) * qd + g(q) + tau_friction(qd) ]   (host, per tick, full state)
tau_motor_i = Kp_i*(p_des_i - p_i) + Kd_i*(v_des_i - v_i) + tau_ff_i            (on-motor, kHz, untouched)
```

Every term of `tau_ff` depends on the whole configuration — that is the MIMO part. It
cancels the coupled dynamics (feedback linearization), leaving approximately decoupled
double integrators, for which per-joint PD is then the *correct* structure. Compute the
model with a rigid-body dynamics library (Pinocchio RNEA).

Why this and not the alternatives:

- **Why not just retune / stiffen?** No headroom: `Kd` is protocol-capped at 5 and J2 is
  already maxed. Feedforward is the only lever left.
- **Why feedforward is safe.** Every firmware safety property survives untouched: the PD
  holds position on a stale command, the comms-loss watchdog disables the motor on link
  loss, and `tau_ff` is clamped. Feedforward **cannot destabilize the inner loop** — model
  error costs tracking accuracy, never stability. The inner loop runs 100×+ faster than any
  host loop (host is 60 Hz today; even a conservative estimate of the closed current/PD loop
  is kHz-class), so the timescale separation behind "SISO PD on the motor + MIMO feedforward
  from the host" holds by a wide margin.
- **Why not full computed-torque *feedback* (host owns torque, Kp=Kd=0).** Stability would
  then depend on host rate/latency; a single stale tick means a limp arm instead of a held
  pose; torque telemetry is broken so there is no measured-torque fallback; model error
  becomes force error directly. Nothing in the teleop/data-collection mission needs it.
  Revisit only for contact-rich force control.
- **Why LQG is rejected as the architecture.** The plant is configuration-varying — a linear
  model holds only at one pose — so a single LQG design cannot cover the workspace. LQG also
  carries no guaranteed robustness margins, and its estimator half solves a problem that
  encoders mostly don't have. A **local, gain-scheduled 2×2 LQR on the J3/J4 subsystem** is a
  legitimate *later* refinement, reserved as a last resort **only if** repeatable residual
  coupling survives inverse-dynamics feedforward (see Phase 6).
- **Why Kalman filtering is deferred.** Add it only if simple filtering proves insufficient.
  Order of operations: (1) timestamp every sample — today stale cached data is
  indistinguishable from fresh; (2) log a static and a slow-moving arm and inspect the actual
  noise spectrum; (3) try an alpha-beta / low-pass filter first; graduate to a per-joint
  constant-velocity/constant-acceleration Kalman filter over (q, qd) **only** if the simple
  filter forces a latency-vs-smoothness tradeoff you can't accept. The 200 Hz interpolator
  (Phase 4) already smooths command noise substantially — measure before adding estimator
  complexity.
- **System ID is structured, not black-box.** Rigid-body dynamics are linear in the inertial
  parameters, `tau = Y(q, qd, qdd) * theta`, so identification is constrained least squares
  anchored on the CAD/URDF prior — not black-box MIMO ID. Order: static multi-pose gravity fit
  → bidirectional friction sweeps → (only if fast motion demands it) bounded persistent
  excitation for torque constants and J3/J4 compliance → payload trials.

---

## 3. Validation gates

Gates decide how far up the ladder we climb. Phases 1–3 deliver value even if later gates
fail. **Every gate experiment produces an annotated plot (PNG) with a 2–3 sentence note on
what changed** — this is a standing rule, not optional.

### Gate 1 — `tau_ff` command-field verification (blocks everything model-based)

Everything model-based hangs on the `tau_ff` command field actually working on this firmware
under clean transport. Command a **constant torque ≤ 2 Nm on a single held joint** and measure
the steady-state deflection.

- **Expected:** `deflection ≈ tau / Kp_eff` (the held joint's PD balances the applied torque).
- **Pass:** deflection matches the prediction in sign and magnitude ⇒ the command field works.
  Bonus: this **calibrates `Kp_eff` per joint in real Nm/rad**, after which *encoder deflection
  becomes the torque measurement* — the arm is its own torque sensor, with no new hardware. At
  rest the impedance loop balances gravity, so `tau_g,i = Kp_eff,i * (p_des_i - p_i)`.
- **Fail:** stop at Phase 1 (plus input shaping); do not build any model-based feedforward.

### Gate 2 — J4→J3 discriminating experiment (rules out software before crediting dynamics)

Before crediting dynamics, rule out the software/CAN explanations. **Excite J4 only, restream
measured-position holds on *all* other joints every tick, and log encoder q/qd (and the raw
torque field) plus `candump` on the same bus.** Three-way outcome:

| Observation | Interpretation | Action |
|---|---|---|
| Command traffic appears on J3's CAN ID (e.g. `0x03`) | Host software is commanding J3 | Fix the bug — **no MIMO build needed** |
| Two motors answer one CAN ID | Firmware/wiring fault | Hardware fix; escalate |
| J3 **encoder** moves with clean CAN (no stray J3 commands) | Real dynamic coupling | Proceed with model-based feedforward |

**Check first:** confirm the original coupling observation was made with all-joint holds active
and on the intended bus. The bus numbering on this platform is crossed (see §6), and a prior
smoke test opened the wrong bus — verify before drawing conclusions.

### Gate 3 — `M_34` sine-cancellation test (justifies the expensive inertia phase)

Cheapest possible proof that inertia feedforward is worth building, requiring no model and no
servo thread. Drive J4 as a sine `A*sin(wt)`, so `qdd_4 = -A*w^2*sin(wt)` is known analytically.
Near a single pose `M_34(q) ≈ const`, so the ideal J3 compensation collapses to a single
sinusoid:

```
tau_ff,3 = -k * sin(wt)     (k is an empirical scalar knob)
```

Sweep `k`, plot J3 encoder deflection vs `k`, and repeat at 2–3 poses and 2 frequencies.

- **Deep minimum at some `k*`:** the coupling is inertial and cancellable ⇒ the inertia phase
  is worthwhile. Free bonus: `k* / (A*w^2)` is the **measured `M_34`**, a check against the URDF.
- **Shallow minimum:** the residual deflection is flexure/backlash that feedforward cannot reach
  ⇒ **skip the inertia phase (Stage D)**; do not spend the servo-thread effort chasing it.

---

## 4. Phased rollout

Phases 1–3 deliver value even if every gate fails; Phase 4 is the only expensive infrastructure
step, justified exactly when Gate 3's minimum is deep. Standing rules apply throughout: **one
process owns the CAN bus; every hardware experiment produces an annotated plot; everything stays
integrable with the upstream teleop stack (behind config flags, legacy path byte-identical).**

### Phase 0 — housekeeping + gates

- Commit any outstanding work-in-progress with the owner's approval (see §6 — never commit or
  move the arm without explicit go-ahead).
- Run **Gate 1**, **Gate 2**, **Gate 3**. Their outcomes prune the plan (Gate 1 fail ⇒ stop at
  Phase 1; Gate 2 software ⇒ fix bug, no MIMO; Gate 3 shallow ⇒ stop at Phase 3).
- **Parallel, zero-code — questions for the actuator vendor / upstream SDK maintainers:**
  (a) re-expose the MIT-style command API in the current (22.04) SDK build — it exists only in
  an older, deleted header today (see §7); (b) does the SDK's real-time joint-position mode
  already apply internal feedforward / payload estimation? The closed SDK contains a full
  kinodynamic solver (gravity, Coriolis, friction, inertia, combined feedforward) and an RLS
  payload estimator, none of it public API — see `metal_sdk/native/kinodynamic/kdl_solver.{h,cpp}`
  and `metal_sdk/native/kinodynamic/payload_estimator/`.

### Phase 1 — J2 quick wins (no model, no new infrastructure)

Target: **≤ 1° overshoot on a ±20° fast stroke, no added lag on a slow sine.**

1. **Stop-aware velocity-FF gating** — zero `v_des` when the leader decelerates or when the
   velocity feedforward points past the target. Small; do first.
2. **Braking envelope** — bound arrival speed by construction with `v_max = sqrt(2 * a_brake * d)`
   in the goal pipeline; start `a_brake ≈ 300 °/s²` for J2.
3. **Input shaping** (fallback) — if overshoot still exceeds ~1°, apply an input shaper to the
   follower target stream. This needs no sensors and no model and targets residual
   overshoot/vibration directly.

### Phase 2 — canonical URDF + structured system ID

**Deliverables:** one canonical, hashed URDF committed to the repo, and a calibrated inertial-
parameter file loaded with a loud hash assertion. The model-loading code must **refuse to run on
hash mismatch**.

1. **Reconcile the two conflicting mass sets and pick one.** This repo currently carries two
   different link-mass sets for the same arm:

   | Source | link2 mass (kg) | Character |
   |---|---|---|
   | `metal_sdk/example/urdf/` and `metal_ros2/src/metal_controller/urdf/` (identical) | 0.893 | rounded, hand-entered |
   | `metal_ros2/src/metal_description/urdf/` | 0.465 | high-precision, CAD-exported |

   **Masses barely matter** — the fit below re-estimates them. **Kinematics must be right** and
   are *not* re-fit: verify link lengths with calipers and do a forward-kinematics spot check
   (command a known q, tape-measure the wrist, compare against the model's FK). Confirm with the
   vendor which mass set is current, commit the chosen URDF, record its SHA256, and gate the
   dynamics code on it.
2. **Static gravity fit (one hardware session).** Gravity torque is linear in the link inertial
   parameters `theta = {m_j, m_j * c_j}`: `tau_g = Y(q) * theta` (Pinocchio static regressor).
   Hold ~15–25 poses spanning the shoulder/elbow range (skip near-singular poses — tiny
   deflections). At each pose settle, average `Δp` over a few seconds, and **approach each pose
   from both directions and average** so static friction cancels. Stack `Kp_eff * Δp = Y(q) * theta`
   and solve ridge-regularized least squares pulled toward the CAD prior. Validate on held-out
   poses. **Pass = static holding torques predicted with no fudge factors** (the legacy leader
   code needs 1.1–1.2× on gravity — that is the bar to beat). If a gripper is fitted, include it
   in `theta`.
3. **Friction ID (one hardware session).** Per joint, run constant-velocity sweeps at
   ±(≈5, 10, 20, 40 °/s) through mid-range. At constant velocity with `v_des` tracking, `Δv ≈ 0`,
   so `tau_motor ≈ Kp_eff * Δp`; subtract the now-known gravity to get friction vs velocity. Fit
   Coulomb + viscous **per direction** (expect asymmetry); the Coulomb magnitude sets the `|qd|`
   deadband. Keep the model simple.

### Phase 3 — gravity + friction feedforward at 60 Hz (Stages A/B)

Runs inside the existing 60 Hz command path — no new infrastructure. Gravity and friction need
only measured `q` and desired velocity `qd_des`, both available today.

**Prep (code):** split the feedforward into independent `gravity_ff` / `friction_ff` config flags
(Coriolis/inertia stay off until Phase 5 — you cannot attribute what you cannot toggle alone);
point the model at the Phase-2 URDF + `theta` with a loud hash assert; remove the legacy
vendor-parity coefficients from the active path; add the §5 rails in code; extend the recorder to
log `tau_ff` and gains per sample; confirm the dynamics call does not stretch the tick (read true
loop-Hz).

**Stage A — gravity, in tripwire order:**
1. Sign check at ~0.1·T_max clamp: static poses, FF on vs off — deflections must **shrink**.
   (Growing ⇒ sign error, and the tiny clamp is exactly why that is survivable.)
2. Static A/B at ~8 poses — `residual / original` deflection = model error %.
3. Slow sine at two poses — **pass = RMS improves *and* becomes pose-independent**, no drift at
   rest, no added lag.
4. Raise the clamp 0.2 → 0.35 → 0.5·T_max, re-checking each step.

**Stage B — friction:** key off `qd_des` (reuse the filtered leader velocity the velocity-FF path
already computes); per-joint deadbands from the Phase-2 Coulomb magnitudes; ramp through zero with
a smooth `tanh`, not a hard sign flip. **Pass = reversal lag ("scallop") shrinks on a slow sine and
the `tau_ff` trace is flat at rest.** Chatter at rest ⇒ Coulomb too hot / deadband too narrow —
**scale down, never fudge up**. Confirm one fast J2 stroke shows no overshoot regression.

**Failure triage:**

| Symptom | Likely cause |
|---|---|
| Deflections grow with FF on | Sign error |
| Improvement is pose-dependent | Local fit residual |
| Chatter at rest | Friction overcooked |
| Slow drift at rest | Gravity slightly off, friction masking it |

**Exit:** A+B become the new baseline (gains untouched throughout, for A/B purity). Closing check
is mission-level: record a short teleop dataset with A+B on and eyeball smoothness before Phase 4
spends effort. Everything behind config flags ⇒ rollback is a config edit.

### Phase 4 — 200 Hz servo thread (the one infrastructure lift)

A dedicated, CAN-owning thread that decouples the control rate from the camera/record frame rate:

- Interpolate the 30/60 Hz targets into a **smooth** `(q_des, qd_des, qdd_des)` via a per-joint
  constant-acceleration filter (alpha-beta-gamma / Kalman). Raw double-differencing of the 60 Hz
  staircase is unusable and is the prerequisite the inertia/Coriolis terms need.
- Restream **all** joints every tick (kills the stale-hold landmines of §7).
- Time-based safety limits (not per-step), so changing the record frame rate no longer changes
  physical limits.
- Timestamped state with a staleness watchdog (makes stale-vs-fresh data distinguishable).
- Command+reply-only bus pattern (≈ 14 frames/tick) to make the higher rate fit the bus budget.

**Pass = stable 200 Hz with no Phase-3 regression.** Do not target >200 Hz until CAN utilization
is measured (see §7).

### Phase 5 — Coriolis + inertia feedforward (Stages C/D)

Turn on the remaining `tau_ff` terms, now that Phase 4 provides smooth `qdd_des`.

- **Stage C — Coriolis:** small at teleop speeds. Pass = nothing worse on fast two-joint motion.
- **Stage D — inertia `M(q) * qdd_des` — the J4→J3 killer.** The disturbance on J3 is dominated by
  `M_34(q) * qdd_4`. **Approved shortcut:** ship gravity + just the `M_34` entry *before* the full
  matrix — it is the shippable first step and directly targets the motivating case. **Pass = the
  motivating test:** a fast J4 stroke with holds elsewhere produces J3 deflection ≤ target.

### Phase 6 — optional, on demonstrated residuals only

- **Local gain-scheduled 2×2 LQR on J3/J4** — only if repeatable residual coupling survives the
  inverse-dynamics feedforward. This is the last resort, not the architecture.
- **Adaptive payload/friction RLS** — after the base model is stable, to track a changing payload
  (the closed SDK's hidden RLS estimator proves feasibility).
- **Parked indefinitely:** full computed-torque *feedback* and task-space impedance/admittance /
  hybrid force-position — all require a kHz-class bus and joint/wrist force sensing this platform
  does not have.

---

## 5. Safety rails (apply from the first feedforward experiment)

- **Torque clamps start small: 10–20% of motor max** (`0.1`–`0.2·T_max`). A sign error *doubles*
  the disturbance instead of cancelling it — verify sign and magnitude on the annotated plot at the
  small clamp before raising stepwise toward `0.5·T_max`.
- **Slew-rate limit** on `tau_ff`.
- **`tau_ff → 0` on stale leader or state data** (gap-reset pattern). Never feed forward off data
  you cannot prove is fresh.
- **Ramp `tau_ff` in over ~1 s at enable** — never step the torque.
- **The comms-loss watchdog stays armed** at all times (it is the safety net any torque-mode work
  depends on).
- **Legacy behavior stays behind config flags**, with the legacy code path byte-identical when the
  flags are off, so rollback is a single config edit.
- **Single CAN bus owner.** Serialize hardware sessions — one process on the bus at a time; check
  for other processes holding the serial device first. Confirm you are on the intended bus (the
  numbering is crossed; see §6).
- **Every experiment produces an annotated plot** (PNG) with a 2–3 sentence note on what changed.
- **Motor register writes are RAM-only** — never save-to-flash; always restore in a `finally` block
  and read back.

---

## 6. Repository workflow and hard safety rule

- **Authoring here, execution on the arm machine.** Code is authored on a workstation and pushed to
  the arm machine with an rsync inner loop that excludes `.git build/ install/ log/` (those are
  build products created in-tree on the machine and must not be clobbered by a `--delete` sync).
- **This is a colcon / ROS 2 Humble workspace.** Builds happen **on the machine, in-tree**
  (`colcon build`, then `source /opt/ros/humble/setup.bash && source install/setup.bash`). The
  native SDK under `metal_sdk/native/` builds there and pip-installs its pybind11 binding.
- **Experiment outputs** (logs/plots) are written **outside the synced repo tree** and copied back
  for analysis — never inside the repo dir, or the next `--delete` sync wipes them.
- **CAN buses.** Two `slcand` USB-serial adapters expose `can0` and `can1`; the device-to-bus
  numbering is physically crossed on this platform, so always confirm the bus by identity, not by
  number.
- **Branch discipline.** All control work lands on a dedicated feature branch off the release branch;
  the end goal is a PR of proven, hardware-validated work. Commit only at milestones (a gate passing,
  a feature proven), and only with the owner's approval.

> **HARD SAFETY RULE.** Never run anything that sends CAN traffic, enables motors, or moves the arm
> without an explicit go-ahead in the current session — ideally with a human physically at the arm.
> **Treat any code that opens `can0`/`can1` as hardware-touching, including "just reading" state:**
> on this stack, reading motor state sends query frames on the bus. Safe without approval: editing,
> `colcon` builds, `import` checks, unit tests that do not open a CAN socket, and passive `candump`
> listening. Anything that instantiates the SDK interface or runs the control/launch scripts counts
> as hardware — ask first. Feedforward experiments must respect the §5 rails.

---

## 7. Implementation rules

**The `tau_ff` structural rule (this is what keeps feedforward from becoming hidden feedback):**

```
tau_ff,i = clamp( g_i(q) + F_i(qd_des,i) + [C(q, qd_des) * qd_des]_i + [M(q) * qdd_des]_i )
```

- **Matrices are evaluated at measured `q`** — compensation is exact where the arm actually is.
- **All motion terms use the *desired* trajectory** (`qd_des`, `qdd_des`), never a measured velocity.
- Because nothing in `tau_ff` multiplies a *measured* velocity, there is **no hidden feedback path
  through host latency**, so model error costs accuracy, never stability.
- Corollary: synthesizing extra damping (`Kd > 5`) via `tau_ff` **violates this rule** — that *is*
  feedback through host latency. It is a separate project, out of scope here.

**Rate placement:**

- **Gravity and friction** need only measured `q` and `qd_des` ⇒ they run at today's 60 Hz (Phase 3),
  no new infrastructure.
- **Coriolis and inertia** need smooth `qdd_des` ⇒ they require the 200 Hz servo thread first
  (Phase 4 before Phase 5). Do not attempt them off raw double-differenced 60 Hz data.

**SDK reachability (why model-based control is built on the host, not in the SDK):** the current
(22.04) SDK build **does not expose the MIT-style command API** — `metal_sdk/native/metal_sdk_interface.h`
offers only `GRAVITY_COMPENSATION`, `RT_JOINT_POSITION`, `NRT_JOINT_POSITION` modes and a
`ComputeGravityTorque(q)` query. The per-tick `(Kp, Kd, p_des, v_des, tau_ff)` command needed for
model-based feedforward is reachable only through the host-side teleop path that packs the MIT frame
directly. Build the feedforward there and keep it integrable with the upstream teleop stack. (Phase 0
asks the vendor to re-expose the MIT API in the SDK build; treat that as a parallel, non-blocking
track.)

**Known software landmines to defend against** (all mitigated by the Phase-4 restream + timestamping):

- The connect/handshake can process an outbound frame as if it were a motor reply.
- Stale cached feedback is currently indistinguishable from fresh feedback — timestamp every sample.
- Partial actions leave un-commanded joints sitting on stale holds — restream all joints every tick.
- Confirm every experiment runs on the intended CAN bus (numbering is crossed).

---

## 8. Known open items (re-ground before acting)

These are assumptions in the evidence base that must be re-verified against the live setup, plus
decisions that are still open. Resolve the starred ones before spending hardware time.

1. **★ Leader / rate assumption.** Parts of the evidence base assume a 60 Hz teleop path with a
   matching leader. The live leader was reportedly a *different* arm driven over the ROS path at
   **~100 Hz**, not the 60 Hz teleop path — and small noise spikes were reported *even with the
   leader static*. The noise/Kalman reasoning and the "60 Hz" framing throughout this plan must be
   re-grounded against the actual leader setup before acting on the estimator sections.
2. **★ CAN bus utilization.** Measure real bus load (`candump`, frame count per tick) **before**
   choosing any control rate above 200 Hz. 200 Hz is heavy under the current request/reply pattern;
   ~400 Hz is only plausible after restructuring to command+reply-only (§4 Phase 4).
3. **★ URDF reconciliation.** The two mass sets in §4 Phase 2 must be reconciled, one chosen,
   committed, and hashed, with the dynamics code failing loudly on hash mismatch. Kinematics
   (lengths, axes, zero pose) must be verified independently — they are not re-fit.
4. **`tau_ff` command field unproven.** Whether the feedforward command field even works on this
   firmware is unverified until Gate 1 passes. It blocks everything model-based — run it first.
5. **Vendor questions (non-blocking, parallel).** (a) Re-expose the MIT command API in the 22.04
   SDK build. (b) Confirm whether `RT_JOINT_POSITION` already applies internal feedforward / payload
   estimation — the closed kinodynamic solver and RLS payload estimator exist in the SDK tree but
   are not public API.
6. **Torque telemetry stays untrusted.** Until proven otherwise, the reported joint torque is
   unusable for analysis; rely on encoder deflection with the Gate-1 `Kp_eff` calibration as the
   torque proxy.
