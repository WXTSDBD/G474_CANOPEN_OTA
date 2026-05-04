#include "301/CO_ODinterface.h"
#include "OD_for_402_20260504.h"

/*
 * Global OD required by CANopen.c / OD.h (OD_ENTRY_* -> &OD->list[...]).
 * Pointer is set in OD_alias_init() to the active generated OD.
 */
OD_t *OD;

void OD_alias_init(void)
{
    OD = OD_for_402_20260504;
}

