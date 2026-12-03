Header header
string[] joint_names

# A usable acceleration and unconstrained IK produced a model torque.
bool active
float64[] inertial_offset    # position offset added to the command, rad
float64[] inertial_torque    # model torque before gating per joint or clipping, N*m
float64[] commanded_torque  # bounded input to the position mapping, N*m
uint32[] torque_clip_count  # per-joint clipping events since the controller started
bool static_mapping        # experimental torque / P conversion is selected

# Which base feedforward ran this cycle: off, legacy or six_dof. A six_dof
# controller that has no fresh attitude or angular acceleration reports
# legacy, because that is what it fell back to.
string mode
# The six_dof torque split into its three pieces, before the weights and
# before clipping, N*m. Their sum is inertial_torque when mode is six_dof and
# they are all zero otherwise. Kept apart because a sign error in one of them
# is invisible in their sum.
float64[] tool_torque    # holding the tool still: M q_ddot_ref
float64[] field_torque   # the per-link inertial force field
float64[] tilt_torque    # gravity rotating in root_name
