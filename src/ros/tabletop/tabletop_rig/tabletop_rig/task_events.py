"""Additional /tabletop/task_event codes; keep the recorded ROS type unchanged.

Codes 1–8 belong to tabletop_interfaces/msg/TaskEvent. In particular, legacy
TRIAL_PRESENTED (3) means arrival at the target pose, NOT a visible stimulus
or a successful trial. A reveal command is intent, not optical confirmation.
"""

SMARTGLASS_REVEAL_COMMANDED = 9
TRIAL_COMPLETED = 10
TRIAL_FAILED = 11
TRIAL_CANCELLED = 12
TRIAL_TIMED_OUT = 13
TASK_COMPLETED = 14
TASK_FAILED = 15
TASK_CANCELLED = 16
TRIAL_ATTEMPT_RETRYING = 17
REWARD_REVEAL_COMMANDED = 18
