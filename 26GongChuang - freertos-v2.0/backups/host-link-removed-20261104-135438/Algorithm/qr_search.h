#ifndef QR_SEARCH_H
#define QR_SEARCH_H

#include <stdint.h>

/* 纯计算模块，不读相机、不发CAN。仅扫码点首次等待，随后按配置距离循环前方/原点/后方/原点。
 * 坐标为地图车心X/Y，车头向上0度、逆时针为正；距离mm、速度RPM、时间ms。
 * 用法：到QR点时Begin一次；唯一运动任务每20msUpdate，再把输出交给原航向环。
 * 识别成功/KEY2后停止调用；不重置全局里程计，不修改后续地图目标。 */
typedef struct {
    uint32_t wait_ms;
    float step_mm, max_rpm; // max_rpm直接作为搜索速度，不经过STM32梯形规划
} QrSearchConfig;

typedef struct {
    float anchor_x, anchor_y, heading_deg, target_x, target_y;
    uint32_t started_ms;
    uint8_t searching, moving, index;
} QrSearch;

typedef struct { float forward_rpm, left_rpm; uint8_t moving, began_step; } QrSearchOutput;

/* 保存实际到站估算位置作为搜索中心，首次计时从本次到站开始。 */
void QrSearch_Begin(QrSearch *search, float x_mm, float y_mm, float heading_deg, uint32_t now_ms);
/* 每周期调用；沿初始航向达到或越过当前目标即切换下一段，不要求二维坐标精确重合。
 * 直接输出设定搜索速度；只含前后分量，横移为0，后续不再静止计时等待。 */
QrSearchOutput QrSearch_Update(QrSearch *search, const QrSearchConfig *config,
                               float x_mm, float y_mm, uint32_t now_ms);
/* 校验15字节2027任务码：三色1~6不重复、两批同色，两个工位组均为1/2/3排列。
 * text必须至少包含15个可读字节；不依赖结尾\0，也不解析颜色HSV或执行搬运动作。 */
int QrSearch_TaskValid(const char *text);

#endif
