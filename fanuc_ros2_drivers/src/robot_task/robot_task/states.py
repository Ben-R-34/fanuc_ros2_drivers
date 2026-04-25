from enum import Enum, auto


class State(Enum):
    IDLE                 = auto()
    MOVE_HOME            = auto()

    # ── Dice pickup (R1 cycle 0 initial pick; R2 after rotation setdown) ──
    OPEN_GRIPPER         = auto()
    APPROACH_DICE        = auto()
    DESCEND_DICE         = auto()
    GRAB_DICE            = auto()
    ASCEND_FROM_DICE     = auto()

    # ── Conveyor pickup (all cycles except R1 cycle 0) ───────────────────
    WAIT_OWN_SENSOR      = auto()   # wait for this robot's prox sensor
    STOP_CONVEYOR        = auto()
    OPEN_GRIPPER_CV      = auto()
    APPROACH_CV_PICKUP   = auto()
    DESCEND_CV_PICKUP    = auto()
    GRAB_FROM_CONVEYOR   = auto()
    ASCEND_CV_PICKUP     = auto()

    # ── Camera inspection loop (shared) ──────────────────────────────────
    SAFE_HOME_TO_CAMERA  = auto()
    WAIT_FOR_CAMERA      = auto()
    CLAIM_CAMERA         = auto()
    APPROACH_CAMERA      = auto()
    DESCEND_TO_CAMERA    = auto()
    INSPECT_AT_CAMERA    = auto()
    ASCEND_FROM_CAMERA   = auto()
    RELEASE_CAMERA       = auto()
    CHECK_PIP_RESULT     = auto()

    # ── Rotation retry (shared) ───────────────────────────────────────────
    SAFE_HOME_TO_SETDOWN = auto()
    APPROACH_SETDOWN     = auto()
    DESCEND_SETDOWN      = auto()
    RELEASE_SETDOWN      = auto()
    ASCEND_SETDOWN       = auto()
    ROTATE_DICE          = auto()

    # ── Conveyor drop + wait for other robot's sensor ─────────────────────
    SAFE_HOME_TO_CV_DROP = auto()
    APPROACH_CV_DROP     = auto()
    DESCEND_CV_DROP      = auto()
    RELEASE_CV_DROP      = auto()
    ASCEND_CV_DROP       = auto()
    START_CONVEYOR       = auto()
    WAIT_OTHER_SENSOR    = auto()

    # ── R2 cycle 2 only: final placement ──────────────────────────────────
    SAFE_HOME_TO_FINAL   = auto()
    APPROACH_FINAL_HOME  = auto()
    DESCEND_FINAL_HOME   = auto()
    RELEASE_FINAL        = auto()
    ASCEND_FINAL_HOME    = auto()

    ADVANCE_CYCLE        = auto()
    FINAL_HOME           = auto()
    COMPLETE             = auto()
    ERROR                = auto()
