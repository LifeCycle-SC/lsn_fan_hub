/********************************** (C) COPYRIGHT *******************************
 * File Name          : UART.h
 * Description        : USB-CDC 下行缓冲（不占用 USART2，避免与风扇 PWM 冲突）
 *******************************************************************************/
#ifndef __UART_H__
#define __UART_H__

#include "stdio.h"
#include "string.h"
#include "debug.h"
#include "ch32x035_usbfs_device.h"
#include "ch32x035_conf.h"

/* 精简缓冲：仅用于上位机命令，不必桥接硬件串口 */
#define DEF_UARTx_RX_BUF_LEN       ( 2 * 64 )
#define DEF_UARTx_TX_BUF_LEN       ( 2 * 64 )
#define DEF_USB_FS_PACK_LEN        DEF_USBD_FS_PACK_SIZE
#define DEF_UARTx_TX_BUF_NUM_MAX   ( DEF_UARTx_TX_BUF_LEN / DEF_USB_FS_PACK_LEN )

#define DEF_UARTx_BAUDRATE         115200
#define DEF_UARTx_STOPBIT          0
#define DEF_UARTx_PARITY           0
#define DEF_UARTx_DATABIT          8
#define DEF_UARTx_RX_TIMEOUT       30
#define DEF_UARTx_USB_UP_TIMEOUT   60000

typedef struct __attribute__((packed)) _UART_CTL
{
    uint16_t Rx_LoadPtr;
    uint16_t Rx_DealPtr;
    volatile uint16_t Rx_RemainLen;
    uint8_t  Rx_TimeOut;
    uint8_t  Rx_TimeOutMax;

    volatile uint16_t Tx_LoadNum;
    volatile uint16_t Tx_DealNum;
    volatile uint16_t Tx_RemainNum;
    volatile uint16_t Tx_PackLen[ DEF_UARTx_TX_BUF_NUM_MAX ];
    uint8_t  Tx_Flag;
    uint8_t  Recv1;
    uint16_t Tx_CurPackLen;
    uint16_t Tx_CurPackPtr;

    uint8_t  USB_Up_IngFlag;
    uint8_t  Recv2;
    uint16_t USB_Up_TimeOut;
    uint8_t  USB_Up_Pack0_Flag;
    uint8_t  USB_Down_StopFlag;

    uint8_t  Com_Cfg[ 8 ];
    uint8_t  Recv3;
    uint8_t  USB_Int_UpFlag;
    uint16_t USB_Int_UpTimeCount;
} UART_CTL, *PUART_CTL;

extern volatile UART_CTL Uart;
extern volatile uint32_t UARTx_Rx_DMACurCount;
extern volatile uint32_t UARTx_Rx_DMALastCount;
extern __attribute__ ((aligned(4))) uint8_t UART2_Tx_Buf[ DEF_UARTx_TX_BUF_LEN ];
extern __attribute__ ((aligned(4))) uint8_t UART2_Rx_Buf[ DEF_UARTx_RX_BUF_LEN ];

extern void UART2_ParaInit( uint8_t mode );
extern void UART2_Init( uint8_t mode, uint32_t baudrate, uint8_t stopbits, uint8_t parity );
extern void UART2_DataTx_Deal( void );
extern void UART2_DataRx_Deal( void );
extern void UART2_USB_Init( void );

#endif
