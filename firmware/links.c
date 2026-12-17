#include "board.h"
#include "ble.h"
#include "cc_pair.h"

/* One reader, one writer per direction. Neither ISR waits for the UART. */
typedef struct {
    USART_TypeDef *uart;
    uint8_t rx[256];
    char tx[REPLY_BYTES], line[REQUEST_BYTES];
    volatile uint8_t in, out, bad;
    volatile uint16_t sent, count;
    uint8_t used, discard;
} Channel;

static Channel usb, radio;
static Radio secure;

/* RM0090 rev. 22, section 24.3.1. Discard the first word, then compare
   each subsequent sample. Never invent a nonce after a hardware error. */
static int boot_random(uint32_t out[4])
{
    RCC->AHB2ENR|=RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR=RNG_CR_RNGEN;
    uint32_t previous=0;
    for (int i=0;i<5;++i) {
        uint32_t sr, tries=100000;
        do {
            sr=RNG->SR;
            if ((sr&(RNG_SR_CECS|RNG_SR_CEIS|RNG_SR_SECS|RNG_SR_SEIS)) || !--tries)
                return 0;
        } while (!(sr&RNG_SR_DRDY));
        uint32_t word=RNG->DR;
        if (i && word==previous) return 0;
        if (i) out[i-1]=word;
        previous=word;
    }
    return 1;
}

static void open_port(Channel *c, USART_TypeDef *u, GPIO_TypeDef *port, unsigned pin,
                      uint8_t af, uint32_t baud, IRQn_Type irq)
{
    c->uart=u;
    GPIO_InitTypeDef g;
    GPIO_StructInit(&g);
    g.GPIO_Pin=3u<<pin;
    g.GPIO_Mode=GPIO_Mode_AF;
    g.GPIO_OType=GPIO_OType_PP;
    g.GPIO_PuPd=GPIO_PuPd_UP;
    g.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_PinAFConfig(port,(uint16_t)pin,af);
    GPIO_PinAFConfig(port,(uint16_t)(pin+1),af);
    GPIO_Init(port,&g);
    USART_InitTypeDef init;
    USART_StructInit(&init);
    init.USART_BaudRate=baud;
    USART_Init(u,&init);
    NVIC_ClearPendingIRQ(irq);
    NVIC_SetPriority(irq,7);
    NVIC_EnableIRQ(irq);
    USART_ITConfig(u,USART_IT_RXNE,ENABLE);
    USART_Cmd(u,ENABLE);
}

void links_init(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA|RCC_AHB1Periph_GPIOC,ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3,ENABLE);
    uint32_t words[4];
    static const uint8_t key[32]=CAR_PAIR_BYTES;
    int good=boot_random(words);
    RNG->CR=0;
    radio_init(&secure,key,good?words:NULL);
    open_port(&usb,USART1,GPIOA,9,GPIO_AF_USART1,115200,USART1_IRQn);
    open_port(&radio,USART3,GPIOC,10,GPIO_AF_USART3,9600,USART3_IRQn);
}

static void service(Channel *c)
{
    USART_TypeDef *u=c->uart;
    unsigned sr=u->SR;
    unsigned errors=USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE;
    if (sr&(errors|USART_SR_RXNE)) {
        uint8_t v=(uint8_t)u->DR, next=(uint8_t)(c->in+1);
        if ((sr&errors) || next==c->out) c->bad=1;
        else {
            c->rx[c->in]=v;
            __DMB();
            c->in=next;
        }
    }
    if ((sr&USART_SR_TXE) && (u->CR1&USART_CR1_TXEIE)) {
        if (c->sent<c->count) u->DR=(uint8_t)c->tx[c->sent++];
        else {
            u->CR1&=~USART_CR1_TXEIE;
            c->count=0;
        }
    }
}

void USART1_IRQHandler(void) { service(&usb); }
void USART3_IRQHandler(void) { service(&radio); }

static void process(Channel *c)
{
    if (c->count) return;
    for (int i=0; i<48 && c->out!=c->in; ++i) {
        uint8_t v=c->rx[c->out++];
        if (c->bad) { c->discard=1; c->bad=0; }
        if (v=='\n') {
            c->line[c->used]=0;
            c->used=0;
            if (c->discard) { c->discard=0; continue; }
            static Snapshot s;
            snapshot(&s);
            int len;
            if (c==&usb) len=respond(c->line,c->tx,&s,&memory,apply_tune);
            else {
                s.writable=(uint8_t)radio_writable();
                s.service=assist;
                len=radio_request(&secure,c->line,c->tx,&s,&memory,apply_radio);
            }
            if (len>0) {
                c->sent=0;
                __DMB();
                c->count=(uint16_t)len;
                c->uart->CR1|=USART_CR1_TXEIE;
            }
            return;
        }
        if (v<32 || v>126 || c->used>=sizeof(c->line)-1) c->discard=1;
        else if (!c->discard) c->line[c->used++]=(char)v;
    }
}

void links_poll(void)
{
    process(&usb);
    process(&radio);
}
