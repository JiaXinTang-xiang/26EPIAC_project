#ifndef MISSION_START_POINT_H
#define MISSION_START_POINT_H

#include <stdint.h>

/* Start point selected by the lower-screen physical button: 1, 2, or 0 when
 * no selection has completed yet. */
uint8_t MissionRoute_Runtime_GetStartPointId(void);

#endif
