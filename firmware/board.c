#include "board.h"
#include "journal.h"
#include "delay.h"
#include "motor.h"

#define SETTINGS ((const Slot *)0x08060000u)
#define SLOT_COUNT (0x20000u/sizeof(Slot))

int restore_board(Config *cfg)
{
    return restore_settings(SETTINGS,SLOT_COUNT,SENSOR_ID,cfg);
}

static int program(const uint32_t *ptr,uint32_t value)
{
    return FLASH_ProgramWord((uint32_t)ptr,value)==FLASH_COMPLETE;
}

int save_board(const Config *cfg)
{
    /* F407 single-bank flash. Only called while parked with both wheels off.
       Invalidate flash data cache before verifying newly programmed words. */
    uint32_t was_cached=FLASH->ACR & FLASH_ACR_DCEN;
    FLASH_DataCacheCmd(DISABLE);
    FLASH_DataCacheReset();
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    int result=store_settings(SETTINGS,SLOT_COUNT,SENSOR_ID,cfg,program);
    FLASH_Lock();
    if (was_cached) FLASH_DataCacheCmd(ENABLE);
    return result;
}

void keys_init(void)
{
    GPIO_InitTypeDef in;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOE,ENABLE);
    GPIO_StructInit(&in);
    in.GPIO_Mode=GPIO_Mode_IN;
    in.GPIO_PuPd=GPIO_PuPd_UP;
    in.GPIO_Pin=GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_Init(GPIOE,&in);
    in.GPIO_Pin=GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_Init(GPIOB,&in);
}

int raw_key(void)
{
    unsigned e=~GPIOE->IDR, b=~GPIOB->IDR;
    unsigned mask=((e>>1)&7u) | ((b>>7)&24u);
    switch (mask) {
        case 0: return KEY_NONE;
        case 1: return UP;
        case 2: return RIGHT;
        case 4: return LEFT;
        case 8: return CENTER;
        case 16: return DOWN;
        default: return MULTIPLE;
    }
}

void timer_init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7,ENABLE);
    TIM7->PSC=839;
    TIM7->ARR=499;
    TIM7->EGR=TIM_EGR_UG;
    TIM7->SR=0;
    NVIC_ClearPendingIRQ(TIM7_IRQn);
    NVIC_SetPriority(TIM7_IRQn,2);
    NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->DIER=TIM_DIER_UIE;
    TIM7->CR1=TIM_CR1_CEN;
}

void watchdog_start(void)
{
    IWDG->KR=0x5555;
    IWDG->PR=3;
    IWDG->RLR=349;
    IWDG->KR=0xaaaa;
    IWDG->KR=0xcccc;
}

void motors_off(void)
{
    /* The PWM timers may not yet be configured during a boot fault. */
    TIM3->CCR3=TIM3->CCR4=4200;
    TIM9->CCR1=TIM9->CCR2=4200;
    TIM3->EGR=TIM9->EGR=TIM_EGR_UG;
}

static void crash(void)
{
    __disable_irq();
    motors_off();
    NVIC_SystemReset();
    for (;;) {}
}

void SysTick_Handler(void) { TimingDelay_Decrement(); }
void HardFault_Handler(void) { crash(); }
void BusFault_Handler(void) { crash(); }
void UsageFault_Handler(void) { crash(); }
void MemManage_Handler(void) { crash(); }
void NMI_Handler(void) { crash(); }
