#include "qr_search.h"
#include <math.h>
#include <string.h>

int QrSearch_TaskValid(const char *text)
{
    unsigned masks[4]={0}, group,i;
    if(!text || text[3]!='+' || text[7]!='+' || text[11]!='+') return 0;
    for(group=0;group<4;group++) {
        unsigned maximum=(group==0 || group==2)?6U:3U;
        for(i=0;i<3;i++) {
            unsigned value=(unsigned char)text[group*4+i]-(unsigned)'0';
            unsigned bit;
            if(value<1U || value>maximum) return 0;
            bit=1U<<value;
            if(masks[group]&bit) return 0;
            masks[group]|=bit;
        }
    }
    return masks[0]==masks[2] && masks[1]==14U && masks[3]==14U;
}

void QrSearch_Begin(QrSearch *search, float x_mm, float y_mm,
                    float heading_deg, uint32_t now_ms)
{
    memset(search, 0, sizeof(*search));
    search->anchor_x = x_mm;
    search->anchor_y = y_mm;
    search->heading_deg = heading_deg;
    search->started_ms = now_ms;
    search->target_x = x_mm;
    search->target_y = y_mm;
}

QrSearchOutput QrSearch_Update(QrSearch *search, const QrSearchConfig *config,
                               float x_mm, float y_mm, uint32_t now_ms)
{
    /* 目标始终相对首次扫码点，实际停车偏差不逐段累加到搜索中心。 */
    static const int8_t offsets[4] = {1, 0, -1, 0};
    QrSearchOutput output = {0};
    float heading_radians = search->heading_deg * 0.01745329252f;
    float forward_x = -sinf(heading_radians);
    float forward_y = cosf(heading_radians);
    float direction = 1.0f;
    float offset_mm;
    float remaining_mm;

    if (!search->searching)
    {
        if ((uint32_t)(now_ms - search->started_ms) < config->wait_ms)
            return output;

        search->searching = 1U;
    }

    if (!search->moving)
    {
        offset_mm = config->step_mm * offsets[search->index];
        search->target_x = search->anchor_x + forward_x * offset_mm;
        search->target_y = search->anchor_y + forward_y * offset_mm;
        search->moving = 1U;
        output.began_step = 1U;
    }

    /* 前方回原点、原点去后方时后退，其余两段前进。 */
    if (search->index == 1U || search->index == 2U)
        direction = -1.0f;

    remaining_mm = (search->target_x - x_mm) * forward_x +
                   (search->target_y - y_mm) * forward_y;
    remaining_mm *= direction;

    /* 只判断前后行程是否达到或越过目标，不等待二维坐标进入误差圆。
     * 允许采样跨过目标，避免要求浮点位置恰好等于设定值而无法换向。 */
    if (remaining_mm <= 0.0f)
    {
        search->moving = 0U;
        search->index = (uint8_t)((search->index + 1U) % 4U);
        return output;
    }

    /* 搜索直接给设定速度；起停响应由电机驱动器按当前参数执行。 */
    output.forward_rpm = direction * config->max_rpm;
    output.moving = 1U;
    /* 搜索只给前后分量；原航向环继续保持车头，下一周期直接开始下一小段。 */
    return output;
}
