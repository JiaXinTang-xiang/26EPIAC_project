#ifndef MISSION_PARSER_H
#define MISSION_PARSER_H

#include "mission_data.h"

#include <stdbool.h>

bool MissionTask_IsValid(const MissionTask_t *task);
bool MissionTask_ParseQrText(const char *text, MissionTask_t *task);

#endif
