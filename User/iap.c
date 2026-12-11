/********************************** (C) COPYRIGHT  *******************************
 * File Name          : iap.c
 * Author             : WCH / Proteus32
 * Version            : V2.0.0
 * Date               : 2026/09/05
 * Description        : IAP — UART protocol v2, WL_FLASH-safe.
 *
 * Protocol v2 (TZ BOOTLOADER_TZ.md v1.0):
 *   - no FLASH_EraseAllPages() (MER) anywhere; ERASE = 252 x 64-B page erase
 *     strictly inside [0x08000000, 0x08003F00);
 *   - END performs no flash operations at all and replies ACK before reset;
 *   - PROM/VERIFY guarded: any attempt outside the app area -> ERR_RANGE
 *     before a single byte is written;
 *   - READ (0x84, addr, u32 LE) dumps 64 B of the whole user flash (read-only);
 *   - status codes: 0x00 OK, 0x01 ERR, 0x02 ERR_RANGE, 0x03 ERR_VERIFY.
 *******************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/
#include "iap.h"
#include "string.h"
#include "flash.h"
#include "core_riscv.h"

/******************************************************************************/

u32 Session_Id       = 0;
u8  Prom_Page_Count  = 0;
u8  Verify_Page_Count = 0;
static union __attribute__((aligned(4)))
{
    u8 bytes[FLASH_PAGE_SIZE + 4];
    u32 words[17];
} Rx;
u8  End_Flag         = 0;

/*********************************************************************
 * @fn      Session_Reset
 *
 * @brief   Reset the UART session state (P5 of the TZ): aborted
 *          sessions must not leak into the next one.
 *
 * @return  none
 */
static void Session_Reset(void)
{
    Prom_Page_Count  = 0;
    Verify_Page_Count = 0;
}

/*********************************************************************
 * @fn      USART1_CFG
 *
 * @brief   GPIOD-USART1 init
 *
 * @return  none
 */
void USART1_CFG(void)
{
    GPIOD->BSHR  = 1UL << 6; /* RX idle high, including when unplugged. */
    GPIOD->CFGLR = 0x48B44444;
    USART1->BRR = 0x34;
    USART1->CTLR1 = USART_CTLR1_UE | USART_CTLR1_TE | USART_CTLR1_RE;
}

/*********************************************************************
 * @fn      RecData_Deal
 *
 * @brief   UART deal data
 *
 * @return  ERR_SUCCESS - SUCCESS
 *          ERR_ERROR - ERROR
 *          ERR_RANGE - out of app-area bounds
 *          ERR_VERIFY - verify mismatch
 *          ERR_Read_Ok - READ completed (data in isp_cmd_t->UART.data)
 */
u8 RecData_Deal(u8 cmd)
{
    u8  i, s;
    u32 a;

    s     = ERR_SUCCESS;

    switch (cmd)
    {
        case CMD_IAP_ERASE:
            /* Page erase the app area [FLASH_Base, FLASH_APP_END) only.
             * 252 x 64 B; WL_FLASH (0x08003F00..0x08003FFF) is never touched. */
            FLASH_Unlock_Fast();
            for (a = FLASH_Base; a < FLASH_APP_END; a += FLASH_PAGE_SIZE)
            {
                FLASH_ErasePage_Fast(a);
            }
            FLASH_Lock_Fast();
            /* Reset session state (P5 of the TZ) */
            Session_Reset();
            Session_Id = Rx.words[0];
            break;

        case CMD_IAP_PROM:
            /* Guard: refuse the whole block BEFORE any write. The 252nd page
             * ends exactly at FLASH_APP_END; nothing beyond may be touched. */
            if (Prom_Page_Count >= (FLASH_APP_END - FLASH_Base) / FLASH_PAGE_SIZE)
            {
                s = ERR_RANGE;
                break;
            }
            /* PROM accepts exactly one complete 64-byte page per command. */
            FLASH_Unlock_Fast();
            CH32_IAP_Program(FLASH_Base + ((u32)Prom_Page_Count << 6), Rx.words);
            ++Prom_Page_Count;
            break;

        case CMD_IAP_VERIFY:
            /* Guard: never verify outside the app area. */
            if (Verify_Page_Count >= (FLASH_APP_END - FLASH_Base) / FLASH_PAGE_SIZE)
            {
                s = ERR_RANGE;
                break;
            }
            for (i = 0; i < FLASH_PAGE_SIZE; i++)
            {
                if (Rx.bytes[4 + i] != *(u8 *)(FLASH_Base + ((u32)Verify_Page_Count << 6) + i))
                {
                    s = ERR_VERIFY;
                    break;
                }
            }
            /* On mismatch the address is NOT advanced: a resend retries
             * the same block. */
            if (s == ERR_SUCCESS)
            {
                ++Verify_Page_Count;
            }
            break;

        case CMD_IAP_END:
            /* No flash operations at all: no magic word, no page erase.
             * Reply ACK (status = ERR_SUCCESS), then main() waits >=100 ms
             * and resets into the application. */
            Session_Reset();
            Session_Id = 0;
            End_Flag = 1;
            break;

        case CMD_IAP_READ:
            /* Payload = target address, u32 little-endian. */
            a = Rx.words[0];
            /* Read-only window: the whole user flash (incl. WL_FLASH),
             * 64-B aligned window — data replaces the request payload. */
            if ((a < FLASH_Base) || (a > FLASH_USER_END - FLASH_PAGE_SIZE))
            {
                s = ERR_RANGE;
                break;
            }
            for (i = 0; i < FLASH_PAGE_SIZE; i++)
            {
                Rx.bytes[i] = *(u8 *)(a + i);
            }
            s = ERR_Read_Ok;
            break;

        case CMD_IAP_PROGRESS:
            /* A progress query only reports RAM state and never reads Flash. */
            Rx.words[1] = Session_Id;
            Rx.bytes[8] = Prom_Page_Count;
            Rx.bytes[9] = Verify_Page_Count;
            memset(&Rx.bytes[10], 0, FLASH_PAGE_SIZE - 10);
            s = ERR_Progress_Ok;
            break;

        default:
            s = ERR_ERROR;
            break;
    }

    return s;
}

/*********************************************************************
 * @fn      PC3_Check
 *
 * @brief   Check PC3 state
 *
 * @return  1 - APP
 *          0 - IAP
 */
u8 PC3_Check(void)
{
    GPIOC->CFGLR = (GPIOC->CFGLR & 0xFFFF0FFF) | 0x00008000;
    GPIOC->BSHR  = 0x00000008;

    /* Delay 10 cycles and check pin state */
    if (GPIOC->INDR & GPIO_Pin_3) return 1;
    __asm__ volatile("nop; nop; nop; nop;");
    return (GPIOC->INDR & GPIO_Pin_3) ? 1 : 0;
}

/*********************************************************************
 * @fn      UART1_SendMultiyData
 *
 * @brief   Send multiple bytes via USART1
 *
 * @param   pbuf - data buffer
 *          num  - number of bytes
 *
 * @return  none
 */
void UART1_SendMultiyData(u8 *pbuf, u8 num)
{
    u8 i = 0;

    while (i < num)
    {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
            ;
        USART_SendData(USART1, pbuf[i]);
        i++;
    }
}

/*********************************************************************
 * @fn      UART1_SendData
 *
 * @brief   USART1 send one byte
 *
 * @param   data - byte to send
 *
 * @return  none
 */
void UART1_SendData(u8 data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
        ;
    USART_SendData(USART1, data);
}

/** @brief Send a 64-byte READ or GET_PROGRESS response frame. */
static void UART1_SendDataResponse(u8 cmd)
{
    u8 i;
    u16 checksum = cmd;

    for (i = 0; i < FLASH_PAGE_SIZE; ++i)
        checksum += Rx.bytes[i];

    UART1_SendData(Uart_Sync_Head1);
    UART1_SendData(Uart_Sync_Head2);
    UART1_SendData(cmd);
    UART1_SendData(0x00);
    UART1_SendMultiyData(Rx.bytes, FLASH_PAGE_SIZE);
    UART1_SendData((u8)checksum);
    UART1_SendData((u8)(checksum >> 8));
    UART1_SendData(Uart_Sync_Head2);
    UART1_SendData(Uart_Sync_Head1);
}

/** @brief Receive a byte, or -1 on timeout. One deadline covers the whole frame. */
static int16_t Uart1_Rx(u32 start)
{
    while (!(USART1->STATR & USART_FLAG_RXNE))
    {
        if ((u32)(SysTick->CNT - start) >= 30000UL) /* 10 ms at 3 MHz */
            return -1;
    }
    return USART1->DATAR & 0xFF;
}

/** @brief Receive and handle one frame. In the startup window accept only READ.
 * @return 1 after a successful READ response, otherwise 0.
 */
u8 UART_Rx_Deal(u8 probe_only)
{
    u32 start = SysTick->CNT;
    u8 i, s;

    if (Uart1_Rx(start) != Uart_Sync_Head1 || Uart1_Rx(start) != Uart_Sync_Head2)
        return 0;
    int16_t cmd = Uart1_Rx(start);
    int16_t len = Uart1_Rx(start);
    if (len < 0 || len > USBD_DATA_SIZE || cmd < 0 ||
        (cmd == CMD_IAP_PROM && len != FLASH_PAGE_SIZE) ||
        (cmd == CMD_IAP_VERIFY && len != FLASH_PAGE_SIZE) ||
        ((cmd == CMD_IAP_READ || cmd == CMD_IAP_PROGRESS) && len != 4) ||
        (probe_only && cmd != CMD_IAP_READ))
        return 0;

    u16 checksum = (u16)(cmd + len);

    /* ERASE and VERIFY carry a checksummed four-byte stub. */
    u8 stub = (cmd == CMD_IAP_ERASE || cmd == CMD_IAP_VERIFY) ? 4 : 0;
    for (i = 0; i < stub + len; ++i)
    {
        int16_t byte = Uart1_Rx(start);
        if (byte < 0)
            return 0;
        Rx.bytes[i] = (u8)byte;
        checksum += (u8)byte;
    }

    if (Uart1_Rx(start) != (u8)checksum ||
        Uart1_Rx(start) != (u8)(checksum >> 8) ||
        Uart1_Rx(start) != Uart_Sync_Head2 ||
        Uart1_Rx(start) != Uart_Sync_Head1)
        return 0;

    s = RecData_Deal((u8)cmd);

    if (s == ERR_Read_Ok || s == ERR_Progress_Ok)
    {
        UART1_SendDataResponse((u8)cmd);
        return 1;
    }

    if (probe_only)
        return 0;

    /* Base response: AA 55 00 ST 55 AA (byte[2] is a constant 0x00, ST is
     * the status code 0x00..0x03). END replies ACK too, then resets. */
    UART1_SendData(Uart_Sync_Head1);
    UART1_SendData(Uart_Sync_Head2);
    UART1_SendData(0x00);
    UART1_SendData(s);
    UART1_SendData(Uart_Sync_Head2);
    UART1_SendData(Uart_Sync_Head1);
    return 0;
}
