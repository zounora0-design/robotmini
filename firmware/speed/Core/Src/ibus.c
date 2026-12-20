/* ============================================================================
 * 文件职责：iBUS 逐字节解析状态机实现（粘包/断包/重同步安全，含错误计数）
 * ========================================================================= */

#include "ibus.h"
#include <stddef.h>

/* 内部工具：清零结构体（不依赖 string.h，保持极简）。
 * 参数：p —— 起始地址；n —— 字节数。返回：无。 */
static void ibus_memzero(void *p, unsigned int n)
{
    unsigned char *q = (unsigned char *)p;
    unsigned int i;
    for (i = 0; i < n; i++) {
        q[i] = 0U;
    }
}

void ibus_init(ibus_t *ib)
{
    if (ib == NULL) {
        return;
    }
    ibus_memzero(ib, (unsigned int)sizeof(ibus_t));
    ib->state = IBUS_ST_HEAD0;
    ib->cnt = 0U;
}

uint16_t ibus_crc16(const uint8_t *p, int len)
{
    uint32_t sum = 0U;
    int i;

    if (p == NULL) {
        return 0U;
    }
    for (i = 0; i < len; i++) {
        sum += (uint32_t)p[i];
    }
    return (uint16_t)(0xFFFFU - (sum & 0xFFFFU));
}

/* 内部工具：帧校验通过后解析 14 路通道（小端）。
 * 参数：ib —— 解析器（buf 已满 32 字节）。返回：无。 */
static void ibus_parse_channels(ibus_t *ib)
{
    int i;
    for (i = 0; i < IBUS_CH_TOTAL; i++) {
        ib->ch_us[i] = (uint16_t)((uint16_t)ib->buf[2 + (2 * i)]
                                | ((uint16_t)ib->buf[3 + (2 * i)] << 8));
    }
}

int ibus_feed(ibus_t *ib, uint8_t byte)
{
    if (ib == NULL) {
        return 0;
    }

    ib->byte_count++;

    switch (ib->state) {
    case IBUS_ST_HEAD0:
        if (byte == IBUS_HEAD0) {
            ib->buf[0] = byte;
            ib->cnt = 1U;
            ib->state = IBUS_ST_HEAD1;
        } else {
            ib->drop_byte_count++;   /* 帧外的杂散字节，丢弃并继续等帧头 */
        }
        return 0;

    case IBUS_ST_HEAD1:
        if (byte == IBUS_HEAD1) {
            ib->buf[1] = byte;
            ib->cnt = 2U;
            ib->state = IBUS_ST_BODY;
        } else if (byte == IBUS_HEAD0) {
            /* 连续两个 0x20：重新认作新帧的第 1 字节（重同步） */
            ib->buf[0] = byte;
            ib->cnt = 1U;
            ib->drop_byte_count++;
        } else {
            ib->state = IBUS_ST_HEAD0;
            ib->cnt = 0U;
            ib->drop_byte_count++;
        }
        return 0;

    case IBUS_ST_BODY:
    default:
        ib->buf[ib->cnt] = byte;
        ib->cnt++;

        if (ib->cnt < (uint8_t)IBUS_FRAME_LEN) {
            return 0;   /* 帧未收满 */
        }

        /* 收满 32 字节：校验 */
        {
            uint16_t calc = ibus_crc16(ib->buf, IBUS_FRAME_LEN - 2);
            uint16_t recv = (uint16_t)((uint16_t)ib->buf[IBUS_FRAME_LEN - 2]
                                     | ((uint16_t)ib->buf[IBUS_FRAME_LEN - 1] << 8));

            if (calc == recv) {
                ibus_parse_channels(ib);
                ib->ok_count++;
                ib->state = IBUS_ST_HEAD0;
                ib->cnt = 0U;
                return 1;
            }

            /* 校验失败：本帧作废。若最后一个字节正好是 0x20，说明下一帧的头
             * 可能已经被吞进本帧，这里就地重同步，避免连续丢帧。 */
            ib->crc_err_count++;
            if (byte == IBUS_HEAD0) {
                ib->buf[0] = byte;
                ib->cnt = 1U;
                ib->state = IBUS_ST_HEAD1;
            } else {
                ib->state = IBUS_ST_HEAD0;
                ib->cnt = 0U;
            }
            return 0;
        }
    }
}

int ibus_feed_frame(ibus_t *ib, const uint8_t *frame, int len)
{
    int i;
    int got = 0;

    if ((ib == NULL) || (frame == NULL) || (len <= 0)) {
        return 0;
    }

    for (i = 0; i < len; i++) {
        if (ibus_feed(ib, frame[i]) != 0) {
            got = 1;
        }
    }
    return got;
}
