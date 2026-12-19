// [新增] STM32F407 bxCAN1 独占 FIFO0 和邮箱0。仅在主循环调用。
#include "main.h"
#include "x42.h"
#include <string.h>

static int wait_bit(volatile uint32_t *reg, uint32_t bit, int set, unsigned ms)
{
    uint32_t start = HAL_GetTick();
    while (!!(*reg & bit) != set)
        if (HAL_GetTick()-start >= ms) return 0;
    return 1;
}

int CarCan_Init(void)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    unsigned tq = clock == 16000000 ? 16 : 21;
    if ((clock != 16000000 && clock != 42000000) ||
        !CAR_BITRATE || clock % (CAR_BITRATE*tq)) return 0;
    unsigned divider = clock / (CAR_BITRATE*tq);
    if (!divider || divider > 1024) return 0;
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_CAN1_FORCE_RESET();
    __HAL_RCC_CAN1_RELEASE_RESET();
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_NART;
    if (!wait_bit(&CAN1->MSR,CAN_MSR_INAK,1,20)) return 0;
    // 16 TQ = 1+12+3, 21 TQ = 1+15+5
    CAN1->BTR = (divider-1) | (tq==16 ? (11U<<16)|(2U<<20) : (14U<<16)|(4U<<20));
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R &= ~1U;
    CAN1->FM1R &= ~1U;
    CAN1->FS1R |= 1U;
    CAN1->FFA1R &= ~1U;
    CAN1->sFilterRegister[0].FR1 = 4;
    CAN1->sFilterRegister[0].FR2 = 6; // extended data frames
    CAN1->FA1R |= 1U;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    GPIO_InitTypeDef pins = { .Pin=GPIO_PIN_0|GPIO_PIN_1, .Mode=GPIO_MODE_AF_PP,
        .Pull=GPIO_PULLUP, .Speed=GPIO_SPEED_FREQ_HIGH, .Alternate=9 };
    HAL_GPIO_Init(GPIOD,&pins);
    CAN1->MCR &= ~CAN_MCR_INRQ;
    return wait_bit(&CAN1->MSR,CAN_MSR_INAK,0,20);
}

static int send_frame(unsigned id, const uint8_t *data, unsigned len)
{
    CAN_TxMailBox_TypeDef *tx = &CAN1->sTxMailBox[0];
    if (!(CAN1->TSR & CAN_TSR_TME0)) return 0;
    uint32_t bytes[2]={0};
    memcpy(bytes,data,len);
    CAN1->TSR=CAN_TSR_RQCP0;
    tx->TDTR=len;
    tx->TDLR=bytes[0];
    tx->TDHR=bytes[1];
    tx->TIR=(id<<3)|5U;
    if (!wait_bit(&CAN1->TSR,CAN_TSR_RQCP0,1,4)) {
        CAN1->TSR=CAN_TSR_ABRQ0;
        wait_bit(&CAN1->TSR,CAN_TSR_TME0,1,2);
        return 0;
    }
    return !!(CAN1->TSR & CAN_TSR_TXOK0);
}

// 一次仅允许一个请求。返回单字节应答，广播发送成功返回 0，失败 -1。
int CarCan_Request(uint8_t addr, const uint8_t *data, unsigned len)
{
    if (!len || len>15) return -1;
    unsigned id = (unsigned)addr<<8;
    for (unsigned i=0;i<3 && (CAN1->RF0R & CAN_RF0R_FMP0);++i)
        CAN1->RF0R=CAN_RF0R_RFOM0;
    if (!send_frame(id,data,len>8?8:len)) return -1;
    if (len>8) {
        uint8_t part[8]={data[0]};
        memcpy(part+1,data+8,len-8);
        if (!send_frame(id+1,part,len-7)) return -1;
    }
    if (!addr) return 0;
    uint32_t start=HAL_GetTick();
    while (HAL_GetTick()-start < 6) {
        if (!(CAN1->RF0R & CAN_RF0R_FMP0)) continue;
        CAN_FIFOMailBox_TypeDef *rx=&CAN1->sFIFOMailBox[0];
        unsigned rid=rx->RIR>>3, dlc=rx->RDTR&15, word=rx->RDLR;
        CAN1->RF0R=CAN_RF0R_RFOM0;
        if (rid==id && dlc==3 && (word&255)==data[0] && ((word>>16)&255)==0x6B)
            return (word>>8)&255;
    }
    return -1;
}
