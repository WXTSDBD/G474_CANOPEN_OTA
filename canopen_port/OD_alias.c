#include "301/CO_ODinterface.h"
#include "OD_Min_20260503.h"

/*
 * Global OD required by CANopen.c / OD.h (OD_ENTRY_* -> &OD->list[...]).
 * ARMCC does not allow OD_t *OD = OD_Min_20260503; (non-constant static initializer).
 */
extern OD_t *OD;

void OD_alias_init(void)
{
    OD = OD_Min_20260503;
}

