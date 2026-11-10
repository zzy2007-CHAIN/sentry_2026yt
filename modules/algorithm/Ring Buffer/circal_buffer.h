#ifndef CIRCAL_BUFFER_H
#define CIRCAL_BUFFER_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// 假设包头定义，如果没有请根据实际协议修改
//#define PACKET_HEAD  0xAA  // 举例，你需要确认实际的包头值

// 定义环形缓冲区大小，根据数据量调整，一般256或512足够
#define VIS_RING_BUFF_SIZE 512

typedef struct {
    uint8_t buffer[VIS_RING_BUFF_SIZE];
    volatile uint16_t head; // 写指针
    volatile uint16_t tail; // 读指针
} RingBuffer_t;

//写入函数
void RingBuff_Write(RingBuffer_t *rb, const uint8_t *data, uint16_t len);
// uint8_t RingBuff_Read_Byte(RingBuffer_t *rb);

// 从环形缓冲区读取一个字节（辅助函数）
bool RingBuff_Read_Byte(RingBuffer_t *rb,uint8_t *data);

//丢弃一个字节
void RingBuff_discard_Byte(RingBuffer_t *rb);

// 获取当前缓冲区有效数据长度
uint16_t RingBuff_Get_Len(RingBuffer_t *rb);

// 查看数据但不移动读指针（用于 Peek 操作）
uint8_t RingBuff_Peek(RingBuffer_t *rb, uint16_t offset);

// 批量读取，返回实际读取的字节数
uint16_t RingBuff_Read_Bulk(RingBuffer_t *rb, uint8_t *output, uint16_t max_len);

//清除函数
void RingBuff_Clear(RingBuffer_t *rb);
#endif //CIRCAL_BUFFER_H
