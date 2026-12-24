#ifndef DIAGNOSTIC_MAPPING_H
#define DIAGNOSTIC_MAPPING_H
/* Offline I/O configuration mask. Candidate IF3 address must be validated
 * by an AS Build. Bit 0 LinkOk, 1 ModuleOk, 2 CycleOk, 3 SyncOk,
 * 4 FailedCycleCount. This indicates mapping only, not healthy hardware. */
#define BR_DIAG_MAP_MASK 31u
#endif
