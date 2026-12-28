/*
 * dwt_timer.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */


#include "dwt_timer.h"

void DWT_Timer_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t DWT_Timer_GetCycle(void)
{
    return DWT->CYCCNT;
}

float DWT_Timer_GetElapsed(uint32_t start, uint32_t end)
{
    uint32_t elapsed_cycles = end - start;

    return (float)elapsed_cycles / (float)SystemCoreClock;
}
