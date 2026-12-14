#include "stm32f10x.h"

/*=============================================================================
 * key_control.c  --  STM32F103 USART1, echo ONLY the last digit of a burst
 *
 * Pins (FireBear / 野火 指南者):
 *   USART1 : PA9 = TX, PA10 = RX, 115200-8-N-1
 *
 * Behaviour:
 *   Send a burst of digits (e.g. "123" or "234"), MCU replies with ONLY
 *   the LAST digit received ("123" -> "3", "234" -> "4").
 *   Non-digit characters (including CR/LF) are ignored.
 *
 * Implementation:
 *   RXNE interrupt  : keep overwriting g_last_digit with each digit.
 *   IDLE interrupt  : bus idle for one frame => burst finished => send it back.
 *   No timer used. USART1 configured by registers, no stm32f10x_usart.c needed.
 *===========================================================================*/

#define DEBUG_USART      USART1

/* APB2 = 72MHz, USARTDIV = 72000000 / (16 * 115200) = 39.0625 -> BRR = 0x0271 */
#define USART1_BRR_115200  ((uint16_t)0x0271)

/* Only the last received digit is kept */
static volatile char    g_last_digit = 0;
static volatile uint8_t g_has_digit  = 0;

/*---------------- USART1 init (register based) ----------------*/
static void USART1_Init(void)
{
    GPIO_InitTypeDef gpio;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA9 -> TX, alternate push-pull */
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA10 -> RX, floating input */
    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* 115200-8-N-1, RXNE + IDLE interrupts */
    DEBUG_USART->BRR = USART1_BRR_115200;
    DEBUG_USART->CR3 = 0x0000;
    DEBUG_USART->CR2 = 0x0000;
    DEBUG_USART->CR1 = USART_CR1_UE   | USART_CR1_TE |
                       USART_CR1_RE   | USART_CR1_RXNEIE |
                       USART_CR1_IDLEIE;

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* Clear any pending flags left from power-up */
    (void)DEBUG_USART->SR;
    (void)DEBUG_USART->DR;
}

/*=============================================================================
 * USART1 interrupt
 *   RXNE : store digit (overwrite -> only the last one survives)
 *   IDLE : one frame of silence -> burst finished -> echo the last digit
 *===========================================================================*/
void USART1_IRQHandler(void)
{
    uint16_t sr;

    sr = DEBUG_USART->SR;    /* snapshot status flags */

    if (sr & USART_SR_RXNE)
    {
        char c = (char)(DEBUG_USART->DR & 0xFF);   /* read DR clears RXNE */

        if ((c >= '0') && (c <= '9'))
        {
            g_last_digit = c;    /* overwrite: keep only the newest digit */
            g_has_digit  = 1;
        }
    }

    if (sr & USART_SR_IDLE)
    {
        volatile uint16_t tmp;
        tmp = DEBUG_USART->SR;   /* read SR then DR clears IDLE flag */
        tmp = DEBUG_USART->DR;
        (void)tmp;

        if (g_has_digit)
        {
            while (!(DEBUG_USART->SR & USART_SR_TXE));
            DEBUG_USART->DR = (uint16_t)g_last_digit;   /* echo ONE digit */
            g_has_digit = 0;
        }
    }
}

/*---------------- main ----------------*/
int main(void)
{
    USART1_Init();

    while (1)
    {
        /* everything is done in the USART1 interrupt */
    }
}
