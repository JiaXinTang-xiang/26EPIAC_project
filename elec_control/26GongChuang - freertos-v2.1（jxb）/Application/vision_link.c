#include "vision_link.h"
#include <string.h>

#define FRAME_TIMEOUT_MS 200U
#define RESULT_AGE_MS 500U
#define MODE_RETRY_MS 250U
#define RESULT_RETRY_MS 800U

static struct {
    VisionObservation observation;
    uint32_t mode_tx_ms, last_rx_ms, query_ms;
    uint16_t request_id;
    uint8_t task, ack, have_result;
} vision;

static VisionRingMeasurement ring_measurement;
static uint32_t ring_measurement_ms;

/* 与 UART_YC F407 模板一致，初值 FFFF，反射多项式 A001。 */
static uint16_t Vision_Crc(const uint8_t *data, uint16_t size)
{
    uint16_t crc = 0xFFFFU;
    while (size-- != 0U)
    {
        crc ^= *data++;
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1U) ? 0xA001U : 0U));
    }
    return crc;
}

uint16_t Vision_Pack(uint8_t *out, uint8_t sof, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    out[0] = sof;
    out[1] = len;
    out[2] = cmd;
    if (len != 0U) memcpy(out + 3, data, len);
    Vision_PutU16(out + 3U + len, Vision_Crc(out + 1, 2U + len));
    out[5U + len] = 0x5AU;
    return (uint16_t)len + 6U;
}

static uint8_t Vision_LengthValid(uint8_t cmd, uint8_t len)
{
    switch (cmd)
    {
    case VISION_ACK: return len == 4U;
    case VISION_DEBUG: return len == 4U || len == 6U;
    case VISION_SETUP:
        return len == VISION_SETUP_LEN || len == VISION_SETUP_TRAY_LEN ||
               len == VISION_SETUP_GRAB_LEN || len == VISION_SETUP_STORE_LEN;
    case VISION_LIGHT: return len == VISION_LIGHT_LEN || len == VISION_LIGHT_BRIGHTNESS_LEN;
    case VISION_BASE_DRIVE: return len == VISION_BASE_DRIVE_LEN;
    case VISION_WORK: return len == VISION_WORK_LEN;
    case VISION_QR: return len == 15U;
    case VISION_MATERIAL: case VISION_RING: return len >= 4U && (len - 4U) % 5U == 0U;
    case VISION_TRACK: return len == VISION_TRACK_LEN;
    case VISION_RING_MEASURE: return len == VISION_RING_MEASURE_LEN;
    default: return 1U;
    }
}

static void Vision_Drain(VisionParser *parser, uint32_t now, VisionFrameHandler handler)
{
    while (parser->size != 0U)
    {
        uint8_t *frame = parser->bytes;
        uint16_t remove = 1U;
        uint16_t frame_size = parser->size >= 2U ? (uint16_t)frame[1] + 6U : 0U;
        if (frame[0] == VISION_SOF_HOST &&
            (parser->size < 3U || Vision_LengthValid(frame[2], frame[1])))
        {
            if (frame_size == 0U || parser->size < frame_size) return;
            if (frame[frame_size - 1U] == 0x5AU &&
                Vision_Crc(frame + 1, frame_size - 4U) == Vision_GetU16(frame + frame_size - 3U))
            {
                handler(frame[2], frame + 3, frame[1], now);
                remove = frame_size;
            }
        }
        parser->size -= remove;
        memmove(frame, frame + remove, parser->size);
        parser->started_ms = now;
    }
}

void Vision_ParseByte(VisionParser *parser, uint8_t byte, uint32_t now, VisionFrameHandler handler)
{
    if (parser->size == 0U)
    {
        if (byte != VISION_SOF_HOST) return;
        parser->started_ms = now;
    }
    parser->bytes[parser->size++] = byte;
    Vision_Drain(parser, now, handler);
}

void Vision_ParseTimeout(VisionParser *parser, uint32_t now, VisionFrameHandler handler)
{
    if (parser->size == 0U || now - parser->started_ms < FRAME_TIMEOUT_MS) return;
    parser->size--;
    memmove(parser->bytes, parser->bytes + 1, parser->size);
    parser->started_ms = now;
    Vision_Drain(parser, now, handler);
}

uint16_t Vision_RequestId(void)
{
    return vision.request_id;
}

void Vision_Invalidate(void)
{
    vision.have_result = 0U;
}

void Vision_SetMode(uint8_t task, uint32_t now)
{
    if (vision.task == task) return;
    vision.task = task;
    if (++vision.request_id == 0U) ++vision.request_id;
    vision.ack = 0U;
    Vision_Invalidate();
    vision.mode_tx_ms = now - MODE_RETRY_MS;
    vision.last_rx_ms = now;
    vision.query_ms = now;
}

void Vision_Poll(uint32_t now, VisionSend send)
{
    if (vision.request_id == 0U) return;
    if ((!vision.ack || (vision.task != VISION_IDLE && now - vision.last_rx_ms >= RESULT_RETRY_MS)) &&
        now - vision.mode_tx_ms >= MODE_RETRY_MS)
    {
        uint8_t payload[4] = {vision.task, 0U, 0U, 0U};
        Vision_PutU16(payload + 2, vision.request_id);
        vision.mode_tx_ms = now;
        (void)send(VISION_MODE, payload, sizeof(payload));
    }
    else if (vision.ack && vision.task == VISION_TASK_QR && now - vision.query_ms >= MODE_RETRY_MS)
    {
        uint8_t payload[2];
        Vision_PutU16(payload, vision.request_id);
        vision.query_ms = now;
        (void)send(VISION_QUERY, payload, sizeof(payload));
    }
}

const VisionObservation *Vision_GetObservation(uint32_t now)
{
    return vision.have_result && now - vision.observation.received_ms <= RESULT_AGE_MS
         ? &vision.observation : NULL;
}

/* 请求号 0 保留作无效，收到链路错误或新坏数据时撤销快照。 */
void Vision_ClearRingMeasurement(void)
{
    ring_measurement.request_id = 0U;
}

const VisionRingMeasurement *Vision_GetRingMeasurement(uint32_t now)
{
    return ring_measurement.request_id != 0U &&
           now - ring_measurement_ms <= RESULT_AGE_MS - ring_measurement.age_ms
         ? &ring_measurement : NULL;
}

/* 解码 Qt 台架单次测量并保留剩余有效时间，单位与 UART 文档一致。 */
uint8_t Vision_ReceiveRingMeasurement(const uint8_t *data, uint8_t len, uint32_t now)
{
    Vision_ClearRingMeasurement();
    if (len != VISION_RING_MEASURE_LEN) return VISION_MEASURE_INVALID;

    VisionRingMeasurement sample;
    sample.request_id = Vision_GetU16(data);
    sample.frame_id = Vision_GetU32(data + 2);
    sample.kind = data[6];
    sample.target = data[7];
    sample.angle_valid = data[8];
    sample.age_ms = Vision_GetU16(data + 9);
    sample.du_tenth_px = Vision_GetI16(data + 11);
    sample.dv_tenth_px = Vision_GetI16(data + 13);
    sample.image_angle_cdeg = Vision_GetI16(data + 15);
    if (sample.request_id == 0U || sample.angle_valid > 1U ||
        (sample.kind != VISION_RING_PARKING && sample.kind != VISION_RING_PLACEMENT) ||
        (sample.kind == VISION_RING_PARKING && sample.target != 2U) ||
        (sample.kind == VISION_RING_PLACEMENT &&
         (sample.target < 1U || sample.target > 3U || sample.angle_valid)) ||
        (!sample.angle_valid && sample.image_angle_cdeg != 0) ||
        sample.image_angle_cdeg < -18000 || sample.image_angle_cdeg > 18000 ||
        sample.du_tenth_px < -6400 || sample.du_tenth_px > 6400 ||
        sample.dv_tenth_px < -4800 || sample.dv_tenth_px > 4800)
        return VISION_MEASURE_INVALID;
    if (sample.age_ms > RESULT_AGE_MS) return VISION_MEASURE_STALE;

    ring_measurement = sample;
    ring_measurement_ms = now;
    return VISION_MEASURE_OK;
}

/* 返回1表示收到了当前跟随采样。其他识别模式通过 Vision_GetObservation 读取。 */
uint8_t Vision_Receive(uint8_t cmd, const uint8_t *data, uint8_t len, uint32_t now,
                       VisionTrackSample *track)
{
    if (len < 2U || vision.request_id == 0U || Vision_GetU16(data) != vision.request_id) return 0U;
    if (cmd == VISION_ACK)
    {
        if (len == 4U && data[2] == vision.task && data[3] == 0U) vision.ack = 1U;
        return 0U;
    }
    if (!vision.ack || len < 3U || data[2] > VISION_OVERFLOW) return 0U;
    uint8_t status = data[2];
    if (vision.task == VISION_TASK_TRACK && cmd == VISION_TRACK && len == VISION_TRACK_LEN)
    {
        track->status = status;
        track->frame_id = Vision_GetU32(data + 3);
        track->age_ms = Vision_GetU16(data + 7);
        track->du = Vision_GetI16(data + 9);
        track->dv = Vision_GetI16(data + 11);
        vision.last_rx_ms = now;
        return 1U;
    }
    VisionObservation *result = &vision.observation;
    if (vision.task == VISION_TASK_QR && cmd == VISION_QR && len == 15U)
    {
        if (status == VISION_OK)
        {
            unsigned offset = 0U;
            for (unsigned i = 0; i < 12; ++i)
            {
                if (data[3 + i] < 1U || data[3 + i] > 6U) { status = VISION_INVALID; break; }
                if (i != 0U && i % 3U == 0U) result->qr[offset++] = '+';
                result->qr[offset++] = (char)('0' + data[3 + i]);
            }
            result->qr[offset] = '\0';
        }
        if (status != VISION_OK) result->qr[0] = '\0';
        result->count = 0U;
    }
    else if (((vision.task == VISION_TASK_MATERIAL && cmd == VISION_MATERIAL) ||
              (vision.task == VISION_TASK_RING && cmd == VISION_RING)) && len >= 4U)
    {
        const uint8_t count = data[3];
        if (count > VISION_MAX_TARGETS || len != 4U + 5U * count ||
            ((status == VISION_OK) != (count != 0U)))
        {
            status = VISION_INVALID;
        }
        else
        {
            const uint8_t *p = data + 4;
            for (unsigned i = 0; i < count; ++i, p += 5)
            {
                VisionTarget *target = &result->targets[i];
                target->id = p[0];
                target->u = Vision_GetI16(p + 1);
                target->v = Vision_GetI16(p + 3);
                if (target->id > (cmd == VISION_MATERIAL ? 6U : 3U) ||
                    target->u < 0 || target->u >= 640 || target->v < 0 || target->v >= 480)
                { status = VISION_INVALID; break; }
            }
        }
        result->count = status == VISION_OK ? count : 0U;
        result->qr[0] = '\0';
    }
    else return 0U;

    result->task = vision.task;
    result->status = status;
    result->received_ms = now;
    vision.have_result = 1U;
    vision.last_rx_ms = now;
    return 0U;
}
