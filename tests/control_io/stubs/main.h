#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { unsigned unused; } DMA_HandleTypeDef;
typedef struct {
    unsigned gState, RxState;
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
#define DMA_IT_HT 1u
#define HAL_UART_STATE_READY 0x20u
#define HAL_UART_STATE_BUSY_TX 0x21u
#define HAL_UART_STATE_BUSY_RX 0x22u
#define __HAL_DMA_DISABLE_IT(dma, flags) ((void)(dma), (void)(flags))
#define __HAL_UNLOCK(uart) ((void)(uart))
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void *TestMemcpy(void *, const void *, size_t);

uint32_t HAL_GetTick(void);
