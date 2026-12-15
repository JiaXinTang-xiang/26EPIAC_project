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

enum {
    VISION_MODE = 0x01, VISION_ACK, VISION_QUERY, VISION_DEBUG,
    VISION_QR = 0x10, VISION_MATERIAL = 0x12, VISION_RING, VISION_TRACK,
    VISION_ARM_STATUS = 0x22, VISION_ECHO_REPORT,
    VISION_MCU_ECHO = 0x7E, VISION_ECHO
};
enum {
    VISION_IDLE = 0, VISION_TASK_MATERIAL = 2, VISION_TASK_RING = 3,
    VISION_TASK_QR = 9, VISION_TASK_TRACK = 11
};
enum {
    VISION_DEBUG_STATUS, VISION_DEBUG_PREPARE, VISION_DEBUG_START,
    VISION_DEBUG_STOP, VISION_DEBUG_ECHO, VISION_DEBUG_TRY_Z,
    VISION_DEBUG_PICK, VISION_DEBUG_RELEASE
};
#define VISION_BENCH_DEFAULT_DEPTH 0xFFFFU
#define VISION_STATUS_HAS_BENCH_Z (1U << 3)
#define VISION_STATUS_PICK_PENDING (1U << 4)
#define VISION_STATUS_CLAW_OPEN (1U << 5)
#define VISION_STATUS_QT_BENCH (1U << 6)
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
uint8_t Vision_Receive(uint8_t cmd, const uint8_t *data, uint8_t len, uint32_t now,
                       VisionTrackSample *track);

#endif
