#ifndef MISSION_DATA_H
#define MISSION_DATA_H

#include <stdint.h>

#define MISSION_ITEM_COUNT 3U
#define MISSION_BATCH_COUNT 2U

/*
 * The QR payload is four groups of three digits:
 *   color_batch1 + ring_batch1 + color_batch2 + ring_batch2
 * Colors use the values 1..6 and ring positions use 1..3.
 */
typedef struct
{
    uint8_t color_batch1[MISSION_ITEM_COUNT];
    uint8_t position_batch1[MISSION_ITEM_COUNT];
    uint8_t color_batch2[MISSION_ITEM_COUNT];
    uint8_t position_batch2[MISSION_ITEM_COUNT];
} MissionTask_t;

#endif
