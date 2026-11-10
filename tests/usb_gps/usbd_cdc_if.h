#ifndef TEST_USBD_CDC_IF_H
#define TEST_USBD_CDC_IF_H
#include <stdint.h>
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 2u
#define USBD_STATE_CONFIGURED 1u
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
typedef struct { void *pClassData; uint8_t dev_state; } USBD_HandleTypeDef;
typedef void (*USBCallback)(uint16_t);
uint8_t *CDCInitRxbufferNcallback(USBCallback transmit, USBCallback receive);
uint8_t CDC_Transmit_HS(uint8_t *buffer, uint16_t length);
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
#endif
