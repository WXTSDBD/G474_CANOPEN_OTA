/*
 * CiA 402 drive state machine — PP / PV / HM with lightweight motion simulation.
 *
 * PP: profiles toward latched target (607A on enable + on CW bit4 new-set-point); updates 6064, 6062, 6041 bit10.
 * PV: 606C tracks 60FF when operation enabled.
 * HM: after enable, short timed sequence sets position reference to 0 and sets 6041 homing attained (bit12).
 */
#include "canopen_402_fsm.h"

#include "OD_for_402_20260504.h"

/* Lower nibble control patterns (6040 bits 0–3), CiA 402 */
#define CW_MASK_TRANSITION 0x0FU
#define CW_SHUTDOWN          0x06U
#define CW_SWITCH_ON         0x07U
#define CW_ENABLE_OPERATION  0x0FU
#define CW_DISABLE_VOLTAGE   0x00U
#define CW_QUICK_STOP        0x02U
#define CW_FAULT_RESET       0x80U
#define CW_NEW_SETPOINT      0x0010U

/* Statusword bits (CiA 402 + common) */
#define SW_READY_SWITCH_ON    0x0021U
#define SW_SWITCHED_ON        0x0023U
#define SW_OP_ENABLED         0x0027U
#define SW_FAULT              0x0008U
#define SW_SWITCH_ON_DISABLED 0x0040U
#define SW_BIT_REMOTE         0x0200U
#define SW_BIT_TARGET_REACHED 0x0400U
#define SW_BIT_HOMING_ATTAINED 0x1000U

#define HM_SIM_DURATION_US    300000U /* ~300 ms simulated homing */
#define PP_VEL_DEFAULT_U_PER_S 1000U  /* if 6081 == 0 */

typedef enum {
    CIA402_ST_SWITCH_ON_DISABLED = 0,
    CIA402_ST_READY_TO_SWITCH_ON,
    CIA402_ST_SWITCHED_ON,
    CIA402_ST_OPERATION_ENABLED,
    CIA402_ST_FAULT,
} cia402_drive_state_t;

static cia402_drive_state_t s_st;
static uint16_t s_prev_cw;

/** PP commanded position (latched). */
static int32_t s_pp_cmd;

/** Homing: 0 idle, 1 running timer, 2 attained (until mode/state exit). */
static uint8_t s_hm_phase;
static uint32_t s_hm_elapsed_us;

static uint8_t mode_allows_operation(int8_t m)
{
    switch (m) {
    case 1:  /* Profile Position */
    case 3:  /* Profile Velocity */
    case 6:  /* Homing */
        return 1U;
    default:
        return 0U;
    }
}

static uint16_t statusword_base(cia402_drive_state_t st)
{
    switch (st) {
    case CIA402_ST_SWITCH_ON_DISABLED:
        return SW_SWITCH_ON_DISABLED;
    case CIA402_ST_READY_TO_SWITCH_ON:
        return SW_READY_SWITCH_ON;
    case CIA402_ST_SWITCHED_ON:
        return SW_SWITCHED_ON;
    case CIA402_ST_OPERATION_ENABLED:
        return SW_OP_ENABLED;
    case CIA402_ST_FAULT:
        return SW_FAULT;
    default:
        return SW_SWITCH_ON_DISABLED;
    }
}

void canopen_402_fsm_init(void)
{
    s_st = CIA402_ST_SWITCH_ON_DISABLED;
    s_prev_cw = OD_for_402_20260504_RAM.x6040_controlword;
    s_pp_cmd = OD_for_402_20260504_RAM.x607A_targetPosition;
    s_hm_phase = 0U;
    s_hm_elapsed_us = 0U;

    OD_for_402_20260504_RAM.x6041_statusword = statusword_base(s_st);
    OD_for_402_20260504_RAM.x6061_modeOfOperationDisplay = OD_for_402_20260504_RAM.x6060_modesOfOperation;
    OD_for_402_20260504_RAM.x603F_errorCode = 0U;
    OD_for_402_20260504_RAM.x6062_positionDemandValue = (uint32_t)s_pp_cmd;
}

void canopen_402_fsm_apply_communication_reset(void)
{
    /* Match OD_for_402_20260504 RAM initializer defaults (402 + motion-related). */
    OD_for_402_20260504_RAM.x603F_errorCode = 0U;
    OD_for_402_20260504_RAM.x6040_controlword = 0U;
    OD_for_402_20260504_RAM.x6060_modesOfOperation = 0;
    OD_for_402_20260504_RAM.x6064_positionActualValue = 0;
    OD_for_402_20260504_RAM.x6062_positionDemandValue = 0U;
    OD_for_402_20260504_RAM.x606C_velocityActualValue = 0U;
    OD_for_402_20260504_RAM.x607A_targetPosition = 0;
    OD_for_402_20260504_RAM.x6081_profileVelocity = 0x000186A0U;
    OD_for_402_20260504_RAM.x6083_profileAcceleration = 0x00002710U;
    OD_for_402_20260504_RAM.x6084_profileDeceleration = 0x00002710U;
    OD_for_402_20260504_RAM.x60FF_targetVelocity = 0U;

    canopen_402_fsm_init();
}

void canopen_402_fsm_set_fault(uint16_t error_code)
{
    s_st = CIA402_ST_FAULT;
    s_hm_phase = 0U;
    OD_for_402_20260504_RAM.x603F_errorCode = error_code;
    OD_for_402_20260504_RAM.x6041_statusword = statusword_base(s_st);
}

static uint16_t build_statusword(uint16_t base, int8_t mode, uint8_t op_active, uint32_t dt_us)
{
    uint16_t sw = base;
    (void)dt_us; /* reserved for future ramp-dependent bits */

    if (s_st != CIA402_ST_FAULT && s_st != CIA402_ST_SWITCH_ON_DISABLED) {
        sw = (uint16_t)(sw | SW_BIT_REMOTE);
    }

    if (op_active && (s_st == CIA402_ST_OPERATION_ENABLED)) {
        if (mode == 1) {
            int32_t a = OD_for_402_20260504_RAM.x6064_positionActualValue;
            int32_t t = s_pp_cmd;
            if (a == t) {
                sw = (uint16_t)(sw | SW_BIT_TARGET_REACHED);
            }
        } else if (mode == 3) {
            /* Velocity matched → treat as "at command" for smoke tests */
            if (OD_for_402_20260504_RAM.x606C_velocityActualValue == OD_for_402_20260504_RAM.x60FF_targetVelocity) {
                sw = (uint16_t)(sw | SW_BIT_TARGET_REACHED);
            }
        } else if (mode == 6 && (s_hm_phase == 2U)) {
            sw = (uint16_t)(sw | SW_BIT_TARGET_REACHED);
            sw = (uint16_t)(sw | SW_BIT_HOMING_ATTAINED);
        }
    }

    return sw;
}

/** PP move toward s_pp_cmd using 6081 as max speed (user units per second). */
static void motion_pp(uint32_t dt_us)
{
    uint32_t pv = OD_for_402_20260504_RAM.x6081_profileVelocity;
    if (pv == 0U) {
        pv = PP_VEL_DEFAULT_U_PER_S;
    }

    int32_t pos = OD_for_402_20260504_RAM.x6064_positionActualValue;
    int32_t tgt = s_pp_cmd;
    int32_t diff = tgt - pos;

    if (diff == 0) {
        OD_for_402_20260504_RAM.x6062_positionDemandValue = (uint32_t)tgt;
        return;
    }

    int64_t step = ((int64_t)pv * (int64_t)dt_us) / 1000000LL;
    if (step < 1LL) {
        step = 1LL;
    }
    if (step > (int64_t)(diff > 0 ? diff : -diff)) {
        step = (int64_t)(diff > 0 ? diff : -diff);
    }
    pos += (int32_t)(diff > 0 ? step : -step);
    OD_for_402_20260504_RAM.x6064_positionActualValue = pos;
    OD_for_402_20260504_RAM.x6062_positionDemandValue = (uint32_t)tgt;
}

static void motion_pv(void)
{
    /* Instant velocity tracking (simulated drive). */
    OD_for_402_20260504_RAM.x606C_velocityActualValue = OD_for_402_20260504_RAM.x60FF_targetVelocity;
}

static void motion_hm(uint32_t dt_us)
{
    if (s_hm_phase != 1U) {
        return;
    }
    s_hm_elapsed_us += dt_us;
    if (s_hm_elapsed_us >= HM_SIM_DURATION_US) {
        OD_for_402_20260504_RAM.x6064_positionActualValue = 0;
        s_pp_cmd = 0;
        OD_for_402_20260504_RAM.x607A_targetPosition = 0;
        OD_for_402_20260504_RAM.x6062_positionDemandValue = 0U;
        s_hm_phase = 2U;
    }
}

void canopen_402_fsm_process(uint32_t timeDifference_us)
{
    uint32_t dt = timeDifference_us;
    if (dt == 0U) {
        dt = 1000U;
    }

    uint16_t cw = OD_for_402_20260504_RAM.x6040_controlword;
    int8_t  mo  = OD_for_402_20260504_RAM.x6060_modesOfOperation;

    OD_for_402_20260504_RAM.x6061_modeOfOperationDisplay = mo;

    /* Fault: only fault reset (bit 7) returns to Switch on disabled */
    if (s_st == CIA402_ST_FAULT) {
        if ((cw & CW_FAULT_RESET) != 0U) {
            s_st = CIA402_ST_SWITCH_ON_DISABLED;
            OD_for_402_20260504_RAM.x603F_errorCode = 0U;
        }
        s_hm_phase = 0U;
        s_prev_cw = cw;
        OD_for_402_20260504_RAM.x6041_statusword = statusword_base(s_st);
        return;
    }

    {
        uint8_t cn = (uint8_t)(cw & CW_MASK_TRANSITION);
        cia402_drive_state_t prev_st = s_st;

        switch (s_st) {
        case CIA402_ST_SWITCH_ON_DISABLED:
            if (cn == CW_SHUTDOWN) {
                s_st = CIA402_ST_READY_TO_SWITCH_ON;
            }
            break;

        case CIA402_ST_READY_TO_SWITCH_ON:
            if (cn == CW_DISABLE_VOLTAGE || cn == CW_SHUTDOWN) {
                s_st = CIA402_ST_SWITCH_ON_DISABLED;
            } else if (cn == CW_SWITCH_ON) {
                s_st = CIA402_ST_SWITCHED_ON;
            }
            break;

        case CIA402_ST_SWITCHED_ON:
            if (cn == CW_SHUTDOWN) {
                s_st = CIA402_ST_READY_TO_SWITCH_ON;
            } else if (cn == CW_DISABLE_VOLTAGE) {
                s_st = CIA402_ST_SWITCH_ON_DISABLED;
            } else if (cn == CW_ENABLE_OPERATION) {
                if (mode_allows_operation(mo)) {
                    s_st = CIA402_ST_OPERATION_ENABLED;
                    if (mo == 1) {
                        s_pp_cmd = OD_for_402_20260504_RAM.x607A_targetPosition;
                        s_hm_phase = 0U;
                    } else if (mo == 6) {
                        s_hm_phase = 1U;
                        s_hm_elapsed_us = 0U;
                    } else {
                        s_hm_phase = 0U;
                    }
                } else if (mo != 0) {
                    s_st = CIA402_ST_FAULT;
                    OD_for_402_20260504_RAM.x603F_errorCode = 0x6320U;
                }
            }
            break;

        case CIA402_ST_OPERATION_ENABLED:
            if (cn == CW_SHUTDOWN) {
                s_st = CIA402_ST_SWITCHED_ON;
            } else if (cn == CW_DISABLE_VOLTAGE) {
                s_st = CIA402_ST_SWITCH_ON_DISABLED;
            } else if (cn == CW_QUICK_STOP) {
                s_st = CIA402_ST_SWITCHED_ON;
            }
            /* PP: latch target on rising edge of bit 4 */
            if ((mo == 1) && (((cw ^ s_prev_cw) & CW_NEW_SETPOINT) != 0U) && ((cw & CW_NEW_SETPOINT) != 0U)) {
                s_pp_cmd = OD_for_402_20260504_RAM.x607A_targetPosition;
            }
            break;

        default:
            s_st = CIA402_ST_SWITCH_ON_DISABLED;
            break;
        }

        /* Leaving Op disables homing simulation */
        if ((prev_st == CIA402_ST_OPERATION_ENABLED) && (s_st != CIA402_ST_OPERATION_ENABLED)) {
            s_hm_phase = 0U;
        }
        if (s_st != CIA402_ST_OPERATION_ENABLED) {
            s_hm_phase = 0U;
        }
        if ((prev_st != CIA402_ST_OPERATION_ENABLED) && (s_st == CIA402_ST_OPERATION_ENABLED) && (mo == 6)) {
            s_hm_phase = 1U;
            s_hm_elapsed_us = 0U;
        }

        s_prev_cw = cw;
    }

    uint8_t op_motion = (uint8_t)((s_st == CIA402_ST_OPERATION_ENABLED) ? 1U : 0U);

    if (op_motion != 0U) {
        if (mo == 1) {
            motion_pp(dt);
        } else if (mo == 3) {
            motion_pv();
        } else if (mo == 6) {
            motion_hm(dt);
        }
    }

    uint16_t base = statusword_base(s_st);
    OD_for_402_20260504_RAM.x6041_statusword = build_statusword(base, mo, op_motion, dt);
}
