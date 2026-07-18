#include "bmi088_clock_mspm0.h"

#include "clock.h"

void Bmi088Clock_Init(void)
{
    mspm0_clock_start_usec_timer();
}

uint32_t Bmi088Clock_NowUs(void)
{
    return mspm0_now_us();
}
