#ifndef VISION_LINK_H
#define VISION_LINK_H

#include <stdint.h>

/* UART_YC：下行 A5、上行 A6，CRC16/Modbus 覆盖 LEN/CMD/PAYLOAD。 */
#define VISION_SOF_HOST 0xA5U
#define VISION_SOF_MCU 0xA6U
#define VISION_MAX_FRAME 261U
#define VISION_MAX_TARGETS 50U
#define VISION_TRACK_LEN 13U
#define VISION_STATUS_LEN 30U
#define VISION_RING_MEASURE_LEN 17U
#define VISION_LIGHT_LEN 3U
#define VISION_LIGHT_BRIGHTNESS_LEN 4U
#define VISION_BASE_DRIVE_LEN 6U
#define VISION_WORK_LEN 6U

enum {
    VISION_MODE = 0x01, VISION_ACK, VISION_QUERY, VISION_DEBUG, VISION_SETUP, VISION_LIGHT, VISION_BASE_DRIVE,
    VISION_WORK,
    VISION_QR = 0x10, VISION_MATERIAL = 0x12, VISION_RING, VISION_TRACK,
    VISION_RING_MEASURE = 0x15, VISION_ARM_STATUS = 0x22, VISION_ECHO_REPORT,
    VISION_RING_MEASURE_ACK, VISION_SETUP_STATUS, VISION_LIGHT_ACK, VISION_BASE_CAPABILITY, VISION_WORK_STATUS,
    VISION_MCU_ECHO = 0x7E, VISION_ECHO
};
/* job(u32), station(u8), op/state(u8)，小端。 */
enum { WORK_BEGIN = 1, WORK_FINISH, WORK_ABORT };
enum { WORK_TRANSIT, WORK_PARKED, WORK_ACTIVE, WORK_RELEASED, WORK_STOPPED };
enum {
    VISION_IDLE = 0, VISION_TASK_MATERIAL = 2, VISION_TASK_RING = 3,
    VISION_TASK_QR = 9, VISION_TASK_TRACK = 11
};
enum {
    VISION_DEBUG_STATUS, VISION_DEBUG_PREPARE, VISION_DEBUG_START,
    VISION_DEBUG_STOP, VISION_DEBUG_ECHO, VISION_DEBUG_TRY_Z,
    VISION_DEBUG_PICK, VISION_DEBUG_RELEASE, VISION_DEBUG_RESET_Z
};
#define VISION_BENCH_DEFAULT_DEPTH 0xFFFFU
/* 状态载荷字节 17，低 4 位为对准帧数。 */
#define VISION_BENCH_FIXED_STORE_VIEW (1U << 4)
#define VISION_BENCH_FIXED_TRACK (1U << 5)
#define VISION_BENCH_MANUAL_Z (1U << 6)
#define VISION_BENCH_Z_HELD (1U << 7)
#define VISION_STATUS_HAS_BENCH_Z (1U << 3)
#define VISION_STATUS_PICK_PENDING (1U << 4)
#define VISION_STATUS_CLAW_OPEN (1U << 5)
#define VISION_STATUS_QT_BENCH (1U << 6)
#define VISION_STATUS_RING_MEASURE (1U << 7)
enum { VISION_RING_PARKING = 1, VISION_RING_PLACEMENT };
enum { VISION_MEASURE_OK, VISION_MEASURE_INVALID, VISION_MEASURE_STALE, VISION_MEASURE_BUSY };
#define VISION_SETUP_LEN 9U
#define VISION_SETUP_TRAY_LEN 10U
#define VISION_SETUP_GRAB_LEN 11U
#define VISION_SETUP_STORE_LEN 15U
enum {
    SETUP_STOP, SETUP_VIEW, SETUP_ABOVE, SETUP_JOG, SETUP_TRY, SETUP_PLACE,
    SETUP_PICK, SETUP_CLAW, SETUP_NUDGE,
    SETUP_FIXED_VIEW, SETUP_FIXED_POINT, SETUP_FIXED_GRAB, SETUP_FIXED_STORE, SETUP_FIXED_VIEW_CUSTOM,
    SETUP_CLAW_OPEN, SETUP_CLAW_CLOSE, SETUP_PARK_VIEW,
    SETUP_TRAY_SELECT, SETUP_TRAY_PICK, SETUP_TRAY_STORE,
    SETUP_FIXED_STORE_PREVIEW, SETUP_FIXED_TRACK_GRAB, SETUP_FIXED_STORE_VIEW
};
#define VISION_SETUP_FIXED (1U << 2)
#define VISION_SETUP_FIXED_LOAD (1U << 3)
enum { SETUP_BUSY, SETUP_DONE, SETUP_REJECTED, SETUP_FAULT, SETUP_STOPPED };
enum { VISION_OK, VISION_NOT_FOUND, VISION_WAITING, VISION_CAMERA_ERROR,
       VISION_STALE, VISION_INVALID, VISION_AMBIGUOUS, VISION_OVERFLOW };

typedef struct {
    uint8_t bytes[VISION_MAX_FRAME];
    uint16_t size;
    uint32_t started_ms;
} VisionParser;

typedef struct {
    uint8_t id;
    int16_t u, v;
} VisionTarget;

typedef struct {
    VisionTarget targets[VISION_MAX_TARGETS];
    char qr[16];
    uint8_t task, status, count;
    uint32_t received_ms;
} VisionObservation;

typedef struct {
    uint32_t frame_id;
    uint16_t age_ms;
    int16_t du, dv;
    uint8_t status;
} VisionTrackSample;

/* 放置页的单次测量。偏差使用矫正图坐标，不能作为底盘或机械臂运动指令。 */
typedef struct {
    uint16_t request_id, age_ms;
    uint32_t frame_id;
    uint8_t kind, target, angle_valid;
    int16_t du_tenth_px, dv_tenth_px, image_angle_cdeg;
} VisionRingMeasurement;

typedef void (*VisionFrameHandler)(uint8_t cmd, const uint8_t *data, uint8_t len, uint32_t now);
typedef uint8_t (*VisionSend)(uint8_t cmd, const uint8_t *data, uint8_t len);

static inline uint16_t Vision_GetU16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline int16_t Vision_GetI16(const uint8_t *p)
{
    uint16_t value = Vision_GetU16(p);
    return (int16_t)(value < 0x8000U ? (int32_t)value : (int32_t)value - 65536L);
}

static inline uint32_t Vision_GetU32(const uint8_t *p)
{
    return (uint32_t)Vision_GetU16(p) | ((uint32_t)Vision_GetU16(p + 2) << 16);
}

static inline void Vision_PutU16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static inline void Vision_PutU32(uint8_t *p, uint32_t value)
{
    Vision_PutU16(p, (uint16_t)value);
    Vision_PutU16(p + 2, (uint16_t)(value >> 16));
}

uint16_t Vision_Pack(uint8_t *out, uint8_t sof, uint8_t cmd, const uint8_t *data, uint8_t len);
void Vision_ParseByte(VisionParser *parser, uint8_t byte, uint32_t now, VisionFrameHandler handler);
void Vision_ParseTimeout(VisionParser *parser, uint32_t now, VisionFrameHandler handler);
void Vision_SetMode(uint8_t mode, uint32_t now);
void Vision_Poll(uint32_t now, VisionSend send);
uint16_t Vision_RequestId(void);
void Vision_Invalidate(void);
const VisionObservation *Vision_GetObservation(uint32_t now);
/* 供机械臂通信任务调用。now 为 HAL_GetTick()，返回有效期内的最近测量。
 * 例如：const VisionRingMeasurement *sample = Vision_GetRingMeasurement(now);
 * 结果由通信任务持有，读者需在同一任务中使用或复制。 */
const VisionRingMeasurement *Vision_GetRingMeasurement(uint32_t now);
uint8_t Vision_ReceiveRingMeasurement(const uint8_t *data, uint8_t len, uint32_t now);
void Vision_ClearRingMeasurement(void);
uint8_t Vision_Receive(uint8_t cmd, const uint8_t *data, uint8_t len, uint32_t now,
                       VisionTrackSample *track);

#endif
