/* ============================================================================
 * 文件职责：FS-iA10B iBUS 串口帧解析对外接口
 *           帧格式：0x20 0x40 + 14 通道 x 2 字节(小端) + 2 字节校验(小端)
 *           共 32 字节；校验 = 0xFFFF - 前 30 字节算术和。
 *           解析器为逐字节状态机，天然支持粘包/断包/重同步。
 * 硬件对应（仅注释）：USART1 每收到 1 字节调用一次 ibus_feed()，
 *           建议放环形缓冲在 1 kHz 节拍里消费，或直接在 RX 中断里喂。
 * ========================================================================= */

#ifndef IBUS_H
#define IBUS_H

#include "param.h"

/* 解析状态 */
typedef enum {
    IBUS_ST_HEAD0 = 0,   /* 等待第 1 个帧头 0x20 */
    IBUS_ST_HEAD1 = 1,   /* 等待第 2 个帧头 0x40 */
    IBUS_ST_BODY  = 2    /* 正在收剩余 30 字节 */
} ibus_state_t;

typedef struct {
    ibus_state_t state;                          /* 当前解析状态 */
    uint8_t buf[IBUS_FRAME_LEN];                 /* 组帧缓冲 */
    uint8_t cnt;                                 /* 已收字节数，0~32 */
    uint16_t ch_us[IBUS_CH_TOTAL];               /* 最近一帧的 14 路通道值 [us] */
    uint32_t ok_count;                           /* 校验通过帧计数 */
    uint32_t crc_err_count;                      /* 校验失败帧计数 */
    uint32_t drop_byte_count;                    /* 帧头同步阶段丢弃的杂散字节数 */
    uint32_t byte_count;                         /* 累计输入字节数（观测波特率是否正常） */
} ibus_t;

/* 初始化解析器。参数：ib —— 结构体。返回：无。 */
void ibus_init(ibus_t *ib);

/* 计算 iBUS 校验和：0xFFFF 减去前 len 字节算术和。
 * 参数：p —— 数据指针；len —— 参与求和的字节数（正常传 IBUS_FRAME_LEN-2 = 30）。
 * 返回：16 位校验值（发送端按小端放入帧尾）。 */
uint16_t ibus_crc16(const uint8_t *p, int len);

/* 逐字节喂入解析器。
 * 参数：ib —— 解析器；byte —— 收到的 1 字节。
 * 返回：1 = 本字节之后组帧完成且校验通过（ch_us 已更新）；0 = 尚未完成或校验失败。 */
int ibus_feed(ibus_t *ib, uint8_t byte);

/* 按帧整体喂入（PC 测试/单元测试方便用）。
 * 参数：ib —— 解析器；frame —— 指向 IBUS_FRAME_LEN 字节；len —— 实际长度（应为 32）。
 * 返回：1 = 期间产出了有效帧；0 = 无有效帧。 */
int ibus_feed_frame(ibus_t *ib, const uint8_t *frame, int len);

#endif /* IBUS_H */
