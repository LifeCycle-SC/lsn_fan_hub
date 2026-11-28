/********************************** (C) COPYRIGHT *******************************
 * File Name          : UART.c
 * Description        : USB-CDC 下行 → 命令解析（无 USART2 硬件桥接）
 *******************************************************************************/
#include "UART.h"
#include "cmd.h"

volatile UART_CTL Uart;
__attribute__ ((aligned(4))) uint8_t UART2_Tx_Buf[ DEF_UARTx_TX_BUF_LEN ];
__attribute__ ((aligned(4))) uint8_t UART2_Rx_Buf[ DEF_UARTx_RX_BUF_LEN ];
volatile uint32_t UARTx_Rx_DMACurCount;
volatile uint32_t UARTx_Rx_DMALastCount;

void UART2_ParaInit( uint8_t mode )
{
    uint8_t i;

    Uart.Rx_LoadPtr = 0;
    Uart.Rx_DealPtr = 0;
    Uart.Rx_RemainLen = 0;
    Uart.Rx_TimeOut = 0;
    Uart.Rx_TimeOutMax = 30;

    Uart.Tx_LoadNum = 0;
    Uart.Tx_DealNum = 0;
    Uart.Tx_RemainNum = 0;
    for( i = 0; i < DEF_UARTx_TX_BUF_NUM_MAX; i++ )
    {
        Uart.Tx_PackLen[ i ] = 0;
    }
    Uart.Tx_Flag = 0;
    Uart.Tx_CurPackLen = 0;
    Uart.Tx_CurPackPtr = 0;

    Uart.USB_Up_IngFlag = 0;
    Uart.USB_Up_TimeOut = 0;
    Uart.USB_Up_Pack0_Flag = 0;
    Uart.USB_Down_StopFlag = 0;
    UARTx_Rx_DMACurCount = 0;
    UARTx_Rx_DMALastCount = 0;

    if( mode )
    {
        Uart.Com_Cfg[ 0 ] = (uint8_t)( DEF_UARTx_BAUDRATE );
        Uart.Com_Cfg[ 1 ] = (uint8_t)( DEF_UARTx_BAUDRATE >> 8 );
        Uart.Com_Cfg[ 2 ] = (uint8_t)( DEF_UARTx_BAUDRATE >> 16 );
        Uart.Com_Cfg[ 3 ] = (uint8_t)( DEF_UARTx_BAUDRATE >> 24 );
        Uart.Com_Cfg[ 4 ] = DEF_UARTx_STOPBIT;
        Uart.Com_Cfg[ 5 ] = DEF_UARTx_PARITY;
        Uart.Com_Cfg[ 6 ] = DEF_UARTx_DATABIT;
        Uart.Com_Cfg[ 7 ] = DEF_UARTx_RX_TIMEOUT;
    }
}

void UART2_Init( uint8_t mode, uint32_t baudrate, uint8_t stopbits, uint8_t parity )
{
    (void)baudrate;
    (void)stopbits;
    (void)parity;
    /* 不初始化 USART2：PA2/PA3 已用于风扇 PWM */
    UART2_ParaInit( mode );
}

void UART2_USB_Init( void )
{
    UART2_ParaInit( 0 );
    USBFSD->UEP2_DMA = (uint32_t)(uint8_t *)&UART2_Tx_Buf[ 0 ];
    USBFSD->UEP2_CTRL_H &= ~USBFS_UEP_R_RES_MASK;
    USBFSD->UEP2_CTRL_H |= USBFS_UEP_R_RES_ACK;
}

void UART2_DataTx_Deal( void )
{
    uint16_t pack_len;
    uint16_t ptr;
    uint16_t i;

    while( Uart.Tx_RemainNum )
    {
        pack_len = Uart.Tx_PackLen[ Uart.Tx_DealNum ];
        ptr = (uint16_t)( Uart.Tx_DealNum * DEF_USB_FS_PACK_LEN );

        for( i = 0; i < pack_len; i++ )
        {
            cmd_feed_byte( UART2_Tx_Buf[ ptr + i ] );
        }

        Uart.Tx_PackLen[ Uart.Tx_DealNum ] = 0;
        Uart.Tx_DealNum++;
        if( Uart.Tx_DealNum >= DEF_UARTx_TX_BUF_NUM_MAX )
        {
            Uart.Tx_DealNum = 0;
        }

        NVIC_DisableIRQ( USBFS_IRQn );
        Uart.Tx_RemainNum--;
        if( ( Uart.USB_Down_StopFlag == 0x01 ) && ( Uart.Tx_RemainNum < 2 ) )
        {
            USBFSD->UEP2_CTRL_H &= ~USBFS_UEP_R_RES_MASK;
            USBFSD->UEP2_CTRL_H |= USBFS_UEP_R_RES_ACK;
            Uart.USB_Down_StopFlag = 0x00;
        }
        NVIC_EnableIRQ( USBFS_IRQn );
    }
}

void UART2_DataRx_Deal( void )
{
    /* 当前不做 USB 上行；应答走 PA7 日志串口 */
}
