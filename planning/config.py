# ---------------------------------------------------------------------------
# Collision-checking safety margins (cm)
#
# Each robot body group is inflated outward along its surface normals by this
# distance before collision checks, so the planner keeps at least this much
# clearance from parts, the fixture, and the other arm. Bigger = safer but
# more conservative: tight grasps and insertions start getting rejected.
#
# NOTE: these are the intended single source of truth but are not wired up yet
# - the values actually in force are the literals in planning/robot/geometry.py
# (get_buffered_gripper_meshes, get_buffered_arm_meshes).
# ---------------------------------------------------------------------------
FINGER_BUFFER = 0.25        # gripper fingers / jaws - kept small: they must
                            # approach parts closely to grasp and insert
HAND_KNUCKLE_BUFFER = 1.0   # gripper hand body + knuckles - never needs contact
ARM_BUFFER = 1.0            # arm links - margin from the scene and the other arm

# ---------------------------------------------------------------------------
# Retract / clearance motion tuning
# ---------------------------------------------------------------------------
RETRACT_OPEN_RATIO = 0.1    # how much wider than the grasp width the jaws open
                            # before backing off a grasp (0 = grasp width,
                            # 1 = fully open)
RETRACT_DELTA_NEAR = 1.0    # Cartesian step size (cm) for the retract-grasp jog
                            # when the gripper starts near the part
RETRACT_DELTA_FAR = 0.5     # Cartesian step size (cm) for the pickup/placement
                            # clearance jog (plan_path_retract). This is a STEP
                            # size, not a distance: smaller = finer, slower, more
                            # reliable; larger = coarser, can overshoot the
                            # target or fail IK. Keep <= ~1.0.
RETRACT_CLEARANCE = 3.0     # distance (cm) the tool must travel collision-free
                            # along the retract direction before a retract jog is
                            # considered done (plan_path_retract extra_clearance).
                            # Raise this to make the arm stand off farther from
                            # the part before it reorients toward the rest pose
                            # (e.g. so an open jaw does not sweep the assembly
                            # during a regrasp). Large values (> ~3) make the
                            # straight-line, fixed-orientation jog brittle: it can
                            # leave the reachable workspace or sweep a link into
                            # the scene, which is a hard planning failure.

CHECK_GRIPPERS_INTERLOCK = False  # check gripper-gripper interlock during
                                  # dual-arm planning

OPEN_RATIO_REST = 0.5      # gripper open ratio held at the rest / park pose

# ---------------------------------------------------------------------------
# Pickup-fixture placement (KUKA dual-arm cell only)
# ---------------------------------------------------------------------------
# Shift the whole pickup board toward the arms (+Y in the workcell frame) by
# this many cm. The KUKA board otherwise sits with its back edge at
# KUKA_TABLE_FRONT_Y + 25 cm, i.e. a 30 cm-deep fixture spans y = [-62.7, -32.7]
# and the arms are at y = +10. Raise this to pull the board closer so a wider
# PART_GAP pack still lands inside the hold arm's reachable workspace; the pickup
# IK for step 0 fails when the board is packed wider than the arm can reach.
#
# Too large and the board runs into the assembly area (centered at y = -15 cm)
# or the near part rows leave the reachable envelope from the other side. After
# changing it, re-run run_fixture_gen.py then run_motion_plan_reliable.py and
# check every seed still solves. The FABRICA_KUKA_FIXTURE_MIN_Y env var, when
# set, overrides both this nudge and the default outright.
KUKA_FIXTURE_MIN_Y_NUDGE = 5.0  # cm toward the arms; 0 = validated default

# ---------------------------------------------------------------------------
# STOMP transport-trajectory singularity recovery (KUKA dual-arm cell only)
#
# Post-processes the free-space *transport* trajectories from run_motion_plan.py
# so they stay farther from arm singularities without getting longer or losing
# the seed's collision-free guarantee. See
# docs/stomp_transport_optimization_plan.md.
#
# The pipeline is bounded two-stage local recovery, run ONLY on transport
# segments whose seed is near-singular:
#   1. singularity-aware RRT-Connect re-plan (near-singular set treated as an
#      obstacle) between the *same*, fixed endpoints - up to STOMP_REPLAN_SEEDS
#      deterministic attempts;
#   2. STOMP polish (local covariance-shaped smoothing + a manipulability hinge);
#   3. fallback: return the seed path unchanged.
# Every returned path is exact-collision-free under the unmodified collision_fn,
# has strictly higher min sigma_min than the seed, and is at most STOMP_LEN_TOL
# longer - otherwise the seed is returned verbatim.
#
# NOTE (2026-09): the thresholds below are seeded from a finite-difference ikpy
# Jacobian survey, NOT the pinocchio metric the implementation uses. The raw
# metric is logged for EVERY transport segment (recovery on or off) so they can
# be calibrated from real sweeps before the firing rate is trusted.
# ---------------------------------------------------------------------------
STOMP_ENABLED             = True   # master switch; run_motion_plan_reliable.py
                                   # --optimize-singularity {auto,on,off}
                                   # overrides ('auto' follows this value)

# --- STOMP core (planning/path/stomp.py) ---
STOMP_N_TIMESTEPS         = 50     # rows the working path is resampled to
STOMP_N_ROLLOUTS          = 16     # noisy rollouts per iteration (K)
STOMP_N_ITERATIONS        = 40     # hard iteration cap; in practice the segment
                                   # wall-clock cap below usually binds first
STOMP_SEGMENT_MAX_SECONDS = 45.0   # ONE budget for the whole recovery of a
                                   # segment (all re-plan attempts + STOMP)
STOMP_NOISE_STDDEV        = 0.08   # rad; scalar or 7-vector, sampled shaped by
                                   # the smoothness covariance
STOMP_LAMBDA              = 0.02   # softmax temperature for cost-weighted
                                   # averaging (smaller = greedier)
STOMP_CONVERGENCE_TOL     = 1e-4   # stop when ||dtheta|| falls below this

# --- STOMP per-state cost weights (planning/path/stomp.py cost_state_fn) ---
STOMP_W_SINGULARITY       = 50.0   # weight on the manipulability hinge
STOMP_W_LENGTH            = 1.0    # weight on the local path-length term
STOMP_C_COLLISION         = 1.0e4  # exact-collision penalty (hard reject in
                                   # acceptance; here just steers rollouts)
STOMP_C_BUFFER            = 5.0e1  # buffer-proximity penalty (keeps the polish
                                   # off the safety buffer, no distance field)
STOMP_C_LIMIT             = 1.0e4  # joint-limit violation penalty (rad, summed)
STOMP_SIGMA_TARGET        = 0.06   # scaled sigma_min the hinge drives toward:
                                   # cost += W_SINGULARITY * max(0, TARGET - s)**2.
                                   # Also the gate's "real collapse" cutoff: a
                                   # flagged segment whose min sigma_min is
                                   # already >= this has no dip to recover
                                   # (endpoint-limited / chronically mediocre) ->
                                   # skipped with skip_reason='no_sigma_collapse'.

# --- gating + re-plan thresholds ---
STOMP_NEAR_SINGULAR_KAPPA = 0.05   # GATE: recovery runs on a transport segment
                                   # only if its seed's min inv_condition < this
STOMP_SIGMA_HARD_MIN      = 0.04   # scaled sigma_min below which the re-plan
                                   # treats a config as an obstacle; also the
                                   # re-plan "target met" level
STOMP_REPLAN_SEEDS        = 2      # max singularity-aware RRT-Connect attempts;
                                   # first attempt that clears the target wins
STOMP_REPLAN_MIN_GAIN     = 1.5    # keep a re-plan only if it multiplies the
                                   # seed's min sigma_min by at least this
STOMP_LEN_TOL             = 0.10   # max fractional path-length increase still
                                   # accepted (measured with the workspace
                                   # distance_fn; joint-space length also logged)
STOMP_CHAR_LENGTH_M       = 0.5    # Jacobian translational-row scaling (iiwa);
                                   # shifts which segments trip the gate/hinge -
                                   # the raw metric is always logged

# ---------------------------------------------------------------------------
# Transport trajectory repair (KUKA dual-arm cell only)
#
# Two independent fixes for pathological transport joint-path lengths whose
# Cartesian endpoints are close (see docs/stomp_transport_optimization_plan.md
# and the "Transport Trajectory Repair" plan):
#   Phase 1  a joint-space term blended into the transport planning metric so
#            RRT-Connect / the smoother stop treating gratuitous wrist windup as
#            "near". A/B tested through TRANSPORT_JS_DISTANCE_BETA alone,
#            independent of the --repair-transport flag; 0.0 == today's metric.
#   Phase 2  branch reconciliation: before the planner runs, re-solve the goal
#            *pose* seeded from q_start and hand RRT the closest collision-free
#            same-pose IK branch.
#   Phase 3  inflation replan: after smoothing, if the seed joint path is still
#            far longer than the endpoints justify, try a direct path + a few
#            independent RRT seeds and keep the shortest joint-space candidate.
#   Phase 4  STOMP fallback in an "inflation mode" for any residual inflation.
#
# Phases 2-4 are gated by TRANSPORT_REPAIR_ENABLED (master switch, default True
# since 2026-09-04) / run_motion_plan --repair-transport {auto,on,off}. Pass
# --repair-transport off (or set TRANSPORT_REPAIR_ENABLED = False) for the
# pre-repair planner: with the flag off AND TRANSPORT_JS_DISTANCE_BETA == 0.0 the
# output is byte-identical to the pre-feature code - every new random draw is on a
# private per-segment Generator and every phase is skipped with zero randomness
# for segments below its threshold.
# ---------------------------------------------------------------------------
TRANSPORT_REPAIR_ENABLED               = True   # master switch for Phases 2-4;
                                                # default ON. --repair-transport
                                                # off disables it per run.
TRANSPORT_JS_DISTANCE_BETA             = 0.0    # Phase 1 blend; 0 == current
                                                # workspace metric exactly
TRANSPORT_JS_DISTANCE_SCALE_CM_PER_RAD = 40.0  # rad -> cm so the workspace and
                                                # joint terms are comparable
TRANSPORT_JS_DISTANCE_WEIGHTS          = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.5)
                                                # per-joint W diagonal; A7
                                                # down-weighted so required wrist
                                                # travel is not over-penalised
TRANSPORT_BRANCH_RECONCILE_MIN_RAD     = 2.0    # only reconcile when the segment
                                                # endpoints are >= this far apart
TRANSPORT_BRANCH_RECONCILE_RATIO       = 0.7    # accept the alt branch only if
                                                # d_alt < ratio * d_direct
TRANSPORT_BRANCH_RECONCILE_SEEDS       = 12     # random restarts in reconcile_ik
TRANSPORT_INFLATION_TOL                = 1.6    # Phase 3 trigger on
                                                # seed_len_js / d_direct
TRANSPORT_INFLATION_MIN_RAD            = 1.0    # ignore inflation on tiny
                                                # segments (d_direct below this)
TRANSPORT_REPLAN_SEEDS                 = 6      # independent RRT seeds in the
                                                # Phase 3 replan (2 if Phase 1
                                                # dissolves the inflation class)
TRANSPORT_REPLAN_MIN_GAIN             = 0.15    # fractional joint-length
                                                # reduction required to accept a
                                                # Phase 3 replan candidate
STOMP_INFLATION_TOL                    = 1.6    # Phase 4 gate on the seed's
                                                # inflation; aliases
                                                # TRANSPORT_INFLATION_TOL
