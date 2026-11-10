#include "circal_buffer.h"

// 全局变量定义
// static RingBuffer_t vis_ring_buff = {0};

//写入函数
void RingBuff_Write(RingBuffer_t *rb, const uint8_t *data, uint16_t len) {
    // 如果待写入数据超过缓冲区大小，只保留最后的部分，正常情况应该不会溢出
    if (len > VIS_RING_BUFF_SIZE) {
        data += (len - VIS_RING_BUFF_SIZE);
        len = VIS_RING_BUFF_SIZE;
        // 此时缓冲区将被完全覆盖
        rb->head = 0;
        rb->tail = 0;
    }

    uint16_t space_available = VIS_RING_BUFF_SIZE - RingBuff_Get_Len(rb);

    // 如果需要丢弃数据
    if (len > space_available) {
        uint16_t to_discard = len - space_available;
        rb->tail = (rb->tail + to_discard) & (VIS_RING_BUFF_SIZE - 1);
    }

    // 分两段拷贝（可能跨越缓冲区末尾）
    uint16_t first_part = VIS_RING_BUFF_SIZE - rb->head;
    if (first_part >= len) {
        memcpy(&rb->buffer[rb->head], data, len);
        rb->head = (rb->head + len) & (VIS_RING_BUFF_SIZE - 1);
    } else {
        memcpy(&rb->buffer[rb->head], data, first_part);
        memcpy(rb->buffer, data + first_part, len - first_part);
        rb->head = len - first_part;  // head现在在第二段末尾
    }

    //旧写法，运行较慢考虑到在终端中运行，因此改成上面的写法
    // for (uint16_t i = 0; i < len; i++) {
    //     rb->buffer[rb->head] = data[i];
    //     rb->head = (rb->head + 1) % VIS_RING_BUFF_SIZE;
    //     // 简单防溢出处理：如果head追上了tail，丢弃最老的一个数据
    //     if (rb->head == rb->tail) {
    //         //rb->tail = (rb->tail + 1) % VIS_RING_BUFF_SIZE;
    //         rb->head = (rb->head + 1) & (VIS_RING_BUFF_SIZE - 1); //防止溢出
    //     }
    // }
}

// 从环形缓冲区读取一个字节（辅助函数）
bool RingBuff_Read_Byte(RingBuffer_t *rb,uint8_t *data) {

    if (RingBuff_Get_Len(rb) == 0) {
        return false;  // 缓冲区空
    }

    *data = rb->buffer[rb->tail];
    rb->tail = (rb->tail + 1) & (VIS_RING_BUFF_SIZE - 1);
    return true;
}

void RingBuff_discard_Byte(RingBuffer_t *rb) {
    rb->tail = (rb->tail + 1) & (VIS_RING_BUFF_SIZE - 1);
}

// 获取当前缓冲区有效数据长度
uint16_t RingBuff_Get_Len(RingBuffer_t *rb) {
    if (rb->head >= rb->tail) {
        return rb->head - rb->tail;
    } else {
        return VIS_RING_BUFF_SIZE - rb->tail + rb->head;
    }
}

// 查看数据但不移动读指针（用于 Peek 操作）
uint8_t RingBuff_Peek(RingBuffer_t *rb, uint16_t offset) {
    return rb->buffer[((rb->tail + offset) & (VIS_RING_BUFF_SIZE - 1))];
}

// 批量读取，返回实际读取的字节数
uint16_t RingBuff_Read_Bulk(RingBuffer_t *rb, uint8_t *output, uint16_t max_len) {
    uint16_t available = RingBuff_Get_Len(rb);
    uint16_t to_read = (max_len < available) ? max_len : available;

    if (to_read == 0) return 0;

    // 分两段拷贝
    uint16_t first_part = VIS_RING_BUFF_SIZE - rb->tail;
    if (first_part >= to_read) {
        memcpy(output, &rb->buffer[rb->tail], to_read);
    } else {
        memcpy(output, &rb->buffer[rb->tail], first_part);
        memcpy(output + first_part, rb->buffer, to_read - first_part);
    }

    rb->tail = (rb->tail + to_read) & (VIS_RING_BUFF_SIZE - 1);
    return to_read;
}

//清除函数
void RingBuff_Clear(RingBuffer_t *rb) {
    rb->head = 0;
    rb->tail = 0;
}




