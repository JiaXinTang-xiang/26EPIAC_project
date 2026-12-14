#ifndef MISSION_ROUTE_RUNTIME_H
#define MISSION_ROUTE_RUNTIME_H

#include "mission_route.h"
#include "localization.h"
#include "mission_start_point.h"

typedef struct
{
    uint8_t valid;
    MissionRoute_Error_t reason;
    uint8_t waypoint_index;
    uint8_t navigation_state;
    uint8_t navigation_fault;
    uint8_t action_status;
    uint32_t tick;
    LocalizationDiagnostics_t localization;
} MissionRouteFaultSnapshot_t;

void MissionRoute_Runtime_Init(void);
void MissionRoute_Runtime_Process(void);
MissionRoute_t *MissionRoute_Runtime_Get(void);
bool MissionRoute_Runtime_Load(const MissionRoute_Waypoint_t *waypoints,
                               uint8_t waypoint_count);
bool MissionRoute_Runtime_Start(void);
/* Start only after the external physical start key is pressed. */
bool MissionRoute_Runtime_ExternalStart(void);
void MissionRoute_Runtime_Cancel(void);
uint8_t MissionRoute_Runtime_GetStartPointId(void);
/* First route error, captured before cleanup; retained through user cancel.
 * Successful load/start and runtime initialization begin a new record. */
bool MissionRoute_Runtime_GetFaultSnapshot(MissionRouteFaultSnapshot_t *snapshot);

#endif
