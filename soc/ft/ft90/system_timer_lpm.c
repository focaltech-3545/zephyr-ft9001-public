/*
 * Copyright (c) 2025 Focaltech Systems CO.,Ltd
 * SPDX-License-Identifier: Apache-2.0
 *
 * System timer low-power companion hooks for FT9001.
 *
 * SysTick stops in the LOWPOWER mode entered by PM_STATE_SUSPEND_TO_IDLE.
 * The TC module keeps running from the PMU 128 kHz clock in that mode and is
 * a LOWPOWER wake-up source, so it is used to wake the MCU for the next kernel
 * timeout and to measure the time spent asleep.
 *
 * TC is a 16-bit down counter: on underflow it raises IF and reloads TCMR.
 */

#include "lowpower_drv.h"
#include "tc_reg.h"
#include <soc.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/timer/system_timer_lpm.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#define FT_TC_NODE DT_NODELABEL(tc0)

/* The TC is owned by these hooks; the counter driver must not also bind to it */
BUILD_ASSERT(!DT_NODE_HAS_STATUS_OKAY(FT_TC_NODE),
             "tc0 is the SysTick low-power companion, keep it disabled for the counter driver");

#define FT_TC     ((TC_TypeDef *)DT_REG_ADDR(FT_TC_NODE))
#define FT_TC_IRQ DT_IRQN(FT_TC_NODE)

/* 128 kHz input clock divided by 16 (WDP = 0b111): 125 us per tick */
#define FT_TC_INPUT_HZ  128000U
#define FT_TC_WDP_DIV16 0x7U
#define FT_TC_FREQ_HZ   (FT_TC_INPUT_HZ / 16U)
#define FT_TC_MAX_TICKS 0xFFFFU

/* Bits that must be 0 for TC to count in every mode, and never reset the chip */
#define FT_TC_HALT_BITS (TC_WAIT | TC_DOZE | TC_STOP | TC_DBG | TC_RN)

/* Bounded wait for IS to clear; a set IS would wake the CPU right away */
#define FT_TC_IS_CLEAR_RETRIES 1000U

#define FT_TC_IRQ_PRIO DT_IRQ(FT_TC_NODE, priority)

#define FT_CPM_MULTICGTCR_TC (1U << 5)

/* Reload value programmed by the last z_sys_clock_lpm_enter() */
static uint16_t lpm_load_ticks;

/* Set by the TC ISR when the wake-up underflow happened */
static volatile bool lpm_alarm_fired;

/*
 * TCCR read-modify-write helper. IF is write-1-to-clear and CU is
 * write-1-to-reload, so both are masked out of the read value and only
 * written when requested through @p set.
 */
static void ft_tc_ctrl_update(uint16_t clear, uint16_t set)
{
    uint16_t tccr = FT_TC->TCCR;

    tccr &= ~(clear | TC_IF | TC_CU | TC_RN);
    FT_TC->TCCR = tccr | set;
}

/* TCCNTR belongs to the TC clock domain, read it until stable (see TC manual) */
static uint32_t ft_tc_get_count(void)
{
    uint16_t c1 = FT_TC->TCCNTR;
    uint16_t c2 = FT_TC->TCCNTR;
    uint16_t c3 = FT_TC->TCCNTR;

    if ((c1 == c2) && (c1 == c3))
    {
        return c1;
    }

    c1 = FT_TC->TCCNTR;
    c1 = FT_TC->TCCNTR;
    return c1;
}

static void ft_tc_isr(const void *arg)
{
    ARG_UNUSED(arg);

    /* One-shot: disable the interrupt and clear the flag */
    ft_tc_ctrl_update(TC_IE, TC_IF);
    lpm_alarm_fired = true;
}

void z_sys_clock_lpm_init(void)
{
    CPM->MULTICGTCR |= FT_CPM_MULTICGTCR_TC;

    /* Interrupt only (RN = 0), never reset; counting in all modes; /16 prescaler */
    ft_tc_ctrl_update(FT_TC_HALT_BITS | TC_IE | (0x7U << TC_WDP_SHIFT),
                      TC_IF | (FT_TC_WDP_DIV16 << TC_WDP_SHIFT));

    /* CU latches the new WDP and TCMR values */
    FT_TC->TCMR = FT_TC_MAX_TICKS;
    ft_tc_ctrl_update(0, TC_CU | TC_IF);

    IRQ_CONNECT(FT_TC_IRQ, FT_TC_IRQ_PRIO, ft_tc_isr, NULL, 0);
    irq_enable(FT_TC_IRQ);
}

void z_sys_clock_lpm_enter(uint64_t max_lpm_time_us)
{
    uint64_t ticks;
    uint32_t retries = FT_TC_IS_CLEAR_RETRIES;

    /* Round down: waking up early is allowed, waking up late is not */
    if (max_lpm_time_us >= ((uint64_t)FT_TC_MAX_TICKS * USEC_PER_SEC) / FT_TC_FREQ_HZ)
    {
        ticks = FT_TC_MAX_TICKS;
    }
    else
    {
        ticks = (max_lpm_time_us * FT_TC_FREQ_HZ) / USEC_PER_SEC;
    }

    lpm_load_ticks = (uint16_t)MAX(ticks, 1U);
    lpm_alarm_fired = false;

    /* Keep the TC and its 128 kHz source clocked in LOWPOWER mode */
    CPM->SLPCFGR |= CPM_SLPCFGR_PMU128K_SLEEP_EN;
    CPM->SLPCFGR2 |= CPM_SLPCFGR2_TC_CLK_SLEEP_EN;

    FT_TC->TCMR = lpm_load_ticks;
    ft_tc_ctrl_update(FT_TC_HALT_BITS, TC_CU | TC_IF);
    NVIC_ClearPendingIRQ(FT_TC_IRQ);

    while (((FT_TC->TCCR & TC_IS) != 0U) && (retries-- > 0U))
    {
    }

    ft_tc_ctrl_update(0, TC_IE);
}

uint64_t z_sys_clock_lpm_exit(void)
{
    bool expired = lpm_alarm_fired || ((FT_TC->TCCR & TC_IF) != 0U);
    uint32_t count = ft_tc_get_count();
    uint32_t ticks;

    ft_tc_ctrl_update(TC_IE, TC_IF);
    NVIC_ClearPendingIRQ(FT_TC_IRQ);

    /* The reload is asynchronous to the CPU: a stale count above the load means ~0 elapsed */
    ticks = (count <= lpm_load_ticks) ? (lpm_load_ticks - count) : 0U;
    if (expired)
    {
        /* One full period up to the underflow, then counting again from the reload */
        ticks += (uint32_t)lpm_load_ticks + 1U;
    }

    return ((uint64_t)ticks * USEC_PER_SEC) / FT_TC_FREQ_HZ;
}
