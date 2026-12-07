Header header
string[] joint_names

# A usable acceleration and unconstrained IK produced a model torque.
bool active
float64[] inertial_offset    # position offset added to the command, rad
float64[] inertial_torque    # legacy model or six_dof weighted request, before joint limits, N*m
float64[] commanded_torque  # bounded input to the position mapping, N*m
float64[] correction_torque # learned joints-by-3 correction on the model torque, N*m
uint32[] torque_clip_count  # per-joint clipping events since the controller started
bool static_mapping        # experimental torque / P conversion is selected

# Which base feedforward law was available this cycle: off, legacy or six_dof.
# A six_dof controller without fresh attitude falls back to legacy.
string mode
string status              # disabled, no_excitation, no_attitude, ik_error, ik_singular, velocity_limited, solver_error, active
bool attitude_fresh
bool angular_target_fresh
bool rotation_excited
# A commanded angular acceleration passed its deadband within the last
# rotation_gate_hold seconds. Latched under either gate, so that a measured-gate
# run still records whether the rotation its gate admitted was ever asked for;
# under the commanded gate this is what rotation_excited follows.
bool rotation_commanded
float64[] translation_torque  # legacy translation, after its original axis weighting and projection, N*m
float64[] tool_torque         # rotational tool increment, weighted, N*m
float64[] field_torque        # rotational wrench increment, weighted, N*m
float64[] tilt_torque         # gravity increment, weighted, N*m
float64[] feedback_position   # integrated Cartesian joint reference before any feedforward, rad
float64[] nominal_position    # after the arm's fixed-base gravity and Coriolis offsets, rad
float64[] final_position      # command after all offsets and bounds, rad
