#include <stdint.h>

/* --------------------------- ???? -------------------------------------- */
#define USART_ECHO_PCLK2        72000000UL
#define USART_ECHO_BAUD          115200UL
#define USART_CHAR_ECHO_NEWLINE  1U
#define USART_ECHO_BANNER        1U

/* --------------------------- ?????? ---------------------------------- */
#define RCC_BASE              0x40021000UL
#define GPIOA_BASE            0x40010800UL
#define USART1_BASE           0x40013800UL
#define NVIC_BASE             0xE000E000UL
#define SCB_BASE              0xE000ED00UL

#define RCC_APB2ENR           (*(volatile uint32_t *)(RCC_BASE    + 0x18UL))
#define GPIOA_CRH             (*(volatile uint32_t *)(GPIOA_BASE  + 0x04UL))
#define GPIOA_ODR             (*(volatile uint32_t *)(GPIOA_BASE  + 0x0CUL))

#define USART1_SR             (*(volatile uint32_t *)(USART1_BASE + 0x00UL))
#define USART1_DR             (*(volatile uint32_t *)(USART1_BASE + 0x04UL))
#define USART1_BRR            (*(volatile uint32_t *)(USART1_BASE + 0x08UL))
#define USART1_CR1            (*(volatile uint32_t *)(USART1_BASE + 0x0CUL))
#define USART1_CR2            (*(volatile uint32_t *)(USART1_BASE + 0x10UL))
#define USART1_CR3            (*(volatile uint32_t *)(USART1_BASE + 0x14UL))

#define NVIC_ISER1            (*(volatile uint32_t *)(NVIC_BASE   + 0x104UL))
#define NVIC_IPR9             (*(volatile uint32_t *)(NVIC_BASE   + 0x44UL))
#define SCB_AIRCR             (*(volatile uint32_t *)(SCB_BASE    + 0x0CUL))

/* ----------------------------- ??? -------------------------------------- */
#define RCC_IOPAEN            (1UL << 2)
#define RCC_USART1EN          (1UL << 14)

#define SR_FE                 (1UL << 1)
#define SR_NE                 (1UL << 2)
#define SR_ORE                (1UL << 3)
#define SR_IDLE               (1UL << 4)
#define SR_RXNE               (1UL << 5)
#define SR_TXE                (1UL << 7)

#define CR1_RE                (1UL << 2)
#define CR1_TE                (1UL << 3)
#define CR1_IDLEIE            (1UL << 4)
#define CR1_RXNEIE            (1UL << 5)
#define CR1_UE                (1UL << 13)

#define USART1_IRQn           37U
#define NVIC_ISER1_USART1     (1UL << (USART1_IRQn - 32U))
#define NVIC_PRIO_GROUP_4     (0x05UL << 8)  /* AIRCR ??4:???????? */

/* -------------------------- ?????? ----------------------------------- */
static volatile char    s_last_char    = '\0';
static volatile uint8_t s_frame_active = 0U;
static volatile uint8_t s_frame_done   = 0U;

/* ------------------------------ ???? ---------------------------------- */
static void UsartEcho_SendByte(uint8_t ch)
{
    while ((USART1_SR & SR_TXE) == 0UL)
    {
    }
    USART1_DR = (uint32_t)ch;
}

static void UsartEcho_SendString(const char *str)
{
    while (*str != '\0')
    {
        UsartEcho_SendByte((uint8_t)*str);
        str++;
    }
}

static void UsartEcho_Init(void)
{
    /* ?? GPIOA?USART1 ?? */
    RCC_APB2ENR |= RCC_IOPAEN | RCC_USART1EN;

    /* PA9(TX):?????? 50MHz  | PA10(RX):???? */
    GPIOA_CRH &= ~(0xFFUL << 4);
    GPIOA_CRH |=  (0x0BUL << 4);
    GPIOA_CRH |=  (0x08UL << 8);
    GPIOA_ODR |=  (1UL << 10);

    USART1_CR1 = 0UL;
    USART1_CR2 = 0UL;
    USART1_CR3 = 0UL;

    /* F1 ??????? */
    USART1_BRR = USART_ECHO_PCLK2 / (16UL * USART_ECHO_BAUD);

    USART1_CR1 = CR1_RE | CR1_TE | CR1_RXNEIE | CR1_IDLEIE | CR1_UE;

    /* ??????,?????? VECTKEY */
    SCB_AIRCR = (SCB_AIRCR & 0xFFFF0000UL) | (0x05FAUL << 16) | NVIC_PRIO_GROUP_4;
    /* USART1 ???,?4,???????? */
    NVIC_IPR9 &= 0x00FFFFFFUL;
    NVIC_IPR9 |= (0x0FUL << 24);
    /* ?? USART1 ?? */
    NVIC_ISER1 = NVIC_ISER1_USART1;

#if USART_ECHO_BANNER
    UsartEcho_SendString("USART1 Char Echo Ready 115200 8N1\r\n");
#endif
}

static void UsartEcho_Process(void)
{
    char c;
    if (s_frame_done != 0U)
    {
        s_frame_done = 0U;
        c = s_last_char;
        UsartEcho_SendByte((uint8_t)c);
#if USART_CHAR_ECHO_NEWLINE
        UsartEcho_SendString("\r\n");
#endif
    }
}

/* --------------------------- ?????? --------------------------------- */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1_SR;

    /* ???????????,? DR ?????? */
    if (sr & (SR_FE | SR_NE | SR_ORE))
    {
        (void)USART1_DR;
    }

    if (sr & SR_RXNE)
    {
        s_last_char = (char)(USART1_DR & 0xFFUL);
        s_frame_active = 1U;
    }

    if (sr & SR_IDLE)
    {
        (void)USART1_DR;
        if (s_frame_active != 0U)
        {
            s_frame_done   = 1U;
            s_frame_active = 0U;
        }
    }
}

/* ------------------------------- ??? ----------------------------------- */
int main(void)
{
    UsartEcho_Init();

    while (1)
    {
        UsartEcho_Process();
    }
}