#include "mission_parser.h"

#include <string.h>

bool MissionTask_IsValid(const MissionTask_t *task)
{
    uint8_t index;

    if (task == NULL)
    {
        return false;
    }

    for (index = 0U; index < MISSION_ITEM_COUNT; index++)
    {
        if ((task->color_batch1[index] < 1U) ||
            (task->color_batch1[index] > 6U) ||
            (task->color_batch2[index] < 1U) ||
            (task->color_batch2[index] > 6U) ||
            (task->position_batch1[index] < 1U) ||
            (task->position_batch1[index] > 3U) ||
            (task->position_batch2[index] < 1U) ||
            (task->position_batch2[index] > 3U))
        {
            return false;
        }
    }

    return true;
}

bool MissionTask_ParseQrText(const char *text, MissionTask_t *task)
{
    uint8_t digits[MISSION_BATCH_COUNT * 2U * MISSION_ITEM_COUNT];
    uint8_t digit_count = 0U;
    uint8_t index;

    if ((text == NULL) || (task == NULL))
    {
        return false;
    }

    for (index = 0U; text[index] != '\0'; index++)
    {
        char character = text[index];

        if (character == '+')
        {
            continue;
        }

        if ((character < '0') || (character > '9') ||
            (digit_count >= (uint8_t)sizeof(digits)))
        {
            return false;
        }
        digits[digit_count++] = (uint8_t)(character - '0');
    }

    if (digit_count != (uint8_t)sizeof(digits))
    {
        return false;
    }

    memcpy(task->color_batch1, &digits[0], MISSION_ITEM_COUNT);
    memcpy(task->position_batch1, &digits[3], MISSION_ITEM_COUNT);
    memcpy(task->color_batch2, &digits[6], MISSION_ITEM_COUNT);
    memcpy(task->position_batch2, &digits[9], MISSION_ITEM_COUNT);

    return MissionTask_IsValid(task);
}
