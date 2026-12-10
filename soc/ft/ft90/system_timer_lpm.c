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
 * TC is a 16-bit down counter: on underflow it raises IF and reloads TCMR, so
 * a reload period is TCMR + 1 ticks. The TCCNTR value read back does not move
 * on FT9001, so the TC is only ever timed through IF.
 *
 * The 128 kHz PMU clock is an RC oscillator (measured 17% slow on FT9001), so
 * its real rate is calibrated at boot against the CPU cycle counter.
 */

#include "lowpower_drv.h"
#include "tc_reg.h"
#include <soc.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/timer/system_timer_lpm.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

/* power.c registers soc_power and is always built with the LPM hooks (PM=y) */
LOG_MODULE_DECLARE(soc_power, CONFIG_SOC_LOG_LEVEL);

#define FT_TC_NODE DT_NODELABEL(tc0)

/* The TC is owned by these hooks; the counter driver must not also bind to it */
BUILD_ASSERT(!DT_NODE_HAS_STATUS_OKAY(FT_TC_NODE),
             "tc0 is the SysTick low-power companion, keep it disabled for the counter driver");

#define FT_TC          ((TC_TypeDef *)DT_REG_ADDR(FT_TC_NODE))
#define FT_TC_IRQ      DT_IRQN(FT_TC_NODE)
#define FT_TC_IRQ_PRIO DT_IRQ(FT_TC_NODE, priority)

/* 128 kHz input clock divided by 16 (WDP = 0b111): nominally 125 us per tick */
#define FT_TC_WDP_DIV16 0x7U
#define FT_TC_FREQ_HZ   (128000U / 16U)
#define FT_TC_MAX_TICKS 0xFFFFU

/*
 * Calibration: time two reload periods of A and B ticks with the CPU cycle
 * counter, their difference cancels any fixed per-period offset. Each period
 * takes 2 reloads (align + measure), ~8 ms in total. The result is accepted
 * within +/-30% of the nominal rate.
 */
#define FT_TC_CAL_TICKS_A 4U
#define FT_TC_CAL_TICKS_B 24U
#define FT_TC_CAL_MIN_HZ  (FT_TC_FREQ_HZ * 7U / 10U)
#define FT_TC_CAL_MAX_HZ  (FT_TC_FREQ_HZ * 13U / 10U)

/*
 * A set WAIT/DOZE/STOP bit stops the TC in that mode (see _tc_set_*_stop()
 * in the FocalTech TC driver), so they must be 0 for the TC to keep counting
 * and wake the MCU from LOWPOWER. DBG = 0 keeps it counting in run mode too,
 * RN = 0 so the TC never resets the chip.
 */
#define FT_TC_HALT_BITS (TC_WAIT | TC_DOZE | TC_STOP | TC_DBG | TC_RN)

/* Bounded wait for IS to clear; a set IS would wake the CPU right away */
#define FT_TC_IS_CLEAR_RETRIES 1000U

/* TC tick rate, set by z_sys_clock_lpm_init() before any enter/exit */
static uint16_t lpm_tc_freq_hz;

/* Reload value programmed by the last z_sys_clock_lpm_enter() */
static uint16_t lpm_load_ticks;

/* Boot calibration outcome, reported once the console is up */
static bool lpm_tc_cal_ok;

/*
 * Set by the TC ISR on the wake-up underflow. IF is not relied on alone:
 * IF only gets set with IE = 1, so it is not assumed to survive IE = 0.
 */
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

static void ft_tc_isr(const void *arg)
{
    ARG_UNUSED(arg);

    /* One-shot: disable the interrupt and clear the flag */
    ft_tc_ctrl_update(TC_IE, TC_IF);
    lpm_alarm_fired = true;
}

/* Wait until TCCR.IF reads @p set, bounded by @p limit_cyc CPU cycles */
static bool ft_tc_wait_if(bool set, uint32_t limit_cyc)
{
    uint32_t t0 = DWT->CYCCNT;

    while (((FT_TC->TCCR & TC_IF) != 0U) != set)
    {
        if ((DWT->CYCCNT - t0) >= limit_cyc)
        {
            return false;
        }
    }

    return true;
}

/*
 * CPU cycles of one reload period of @p ticks ticks, 0 on timeout. The first
 * underflow aligns the start on a tick edge.
 */
static uint32_t ft_tc_measure_period(uint32_t ticks, uint32_t limit_cyc)
{
    uint32_t t1;

    FT_TC->TCMR = (uint16_t)(ticks - 1U);
    ft_tc_ctrl_update(0U, TC_CU | TC_IF);

    if (!ft_tc_wait_if(false, limit_cyc) || !ft_tc_wait_if(true, limit_cyc))
    {
        return 0U;
    }
    t1 = DWT->CYCCNT;

    /* Clear IF and make sure it reads back 0 before waiting for the next one */
    ft_tc_ctrl_update(0U, TC_IF);
    if (!ft_tc_wait_if(false, limit_cyc) || !ft_tc_wait_if(true, limit_cyc))
    {
        return 0U;
    }

    return DWT->CYCCNT - t1;
}

/*
 * Measure the TC tick rate against DWT CYCCNT (clocked like SysTick). Runs
 * from the system timer init with interrupts still locked and the TC IRQ not
 * enabled in the NVIC yet, so nothing else touches IF meanwhile. IE must be
 * set: the TC does not raise IF on underflow with IE = 0.
 */
static void ft_tc_calibrate(void)
{
    const uint32_t cpu_hz = sys_clock_hw_cycles_per_sec();
    /* Twice the longest period at the slowest accepted rate */
    const uint32_t limit_cyc = (uint32_t)(((uint64_t)cpu_hz * FT_TC_CAL_TICKS_B * 2U) / FT_TC_CAL_MIN_HZ);
    /* Leave the trace/debug block as found, it may keep power on in sleep */
    const uint32_t demcr = CoreDebug->DEMCR;
    uint32_t dwt_ctrl;
    uint32_t period_a;
    uint32_t period_b;
    uint32_t hz;

    CoreDebug->DEMCR = demcr | CoreDebug_DEMCR_TRCENA_Msk;
    dwt_ctrl = DWT->CTRL;

    if ((dwt_ctrl & DWT_CTRL_NOCYCCNT_Msk) != 0U)
    {
        CoreDebug->DEMCR = demcr;
        return;
    }

    DWT->CTRL = dwt_ctrl | DWT_CTRL_CYCCNTENA_Msk;
    ft_tc_ctrl_update(0U, TC_IE);

    period_a = ft_tc_measure_period(FT_TC_CAL_TICKS_A, limit_cyc);
    period_b = ft_tc_measure_period(FT_TC_CAL_TICKS_B, limit_cyc);

    ft_tc_ctrl_update(TC_IE, TC_IF);
    NVIC_ClearPendingIRQ(FT_TC_IRQ);
    DWT->CTRL = dwt_ctrl;
    CoreDebug->DEMCR = demcr;

    if ((period_a == 0U) || (period_b <= period_a))
    {
        return;
    }

    hz = (uint32_t)(((uint64_t)(FT_TC_CAL_TICKS_B - FT_TC_CAL_TICKS_A) * cpu_hz) / (period_b - period_a));
    if ((hz >= FT_TC_CAL_MIN_HZ) && (hz <= FT_TC_CAL_MAX_HZ))
    {
        lpm_tc_freq_hz = (uint16_t)hz;
        lpm_tc_cal_ok = true;
    }
}

static int ft_tc_cal_report(void)
{
    if (lpm_tc_cal_ok)
    {
        LOG_INF("TC %u Hz", lpm_tc_freq_hz);
    }
    else
    {
        LOG_WRN("TC calibration failed, %u Hz", lpm_tc_freq_hz);
    }

    return 0;
}
SYS_INIT(ft_tc_cal_report, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

void z_sys_clock_lpm_init(void)
{
    lpm_tc_freq_hz = FT_TC_FREQ_HZ;

    /* Keep the TC and its 128 kHz source clocked in LOWPOWER mode */
    CPM->SLPCFGR |= CPM_SLPCFGR_PMU128K_SLEEP_EN;
    CPM->SLPCFGR2 |= CPM_SLPCFGR2_TC_CLK_SLEEP_EN;

    /* Interrupt only (RN = 0), never reset; counting in all modes; /16 prescaler */
    ft_tc_ctrl_update(FT_TC_HALT_BITS | TC_IE | (0x7U << TC_WDP_SHIFT), FT_TC_WDP_DIV16 << TC_WDP_SHIFT);

    ft_tc_calibrate();

    IRQ_CONNECT(FT_TC_IRQ, FT_TC_IRQ_PRIO, ft_tc_isr, NULL, 0);
    irq_enable(FT_TC_IRQ);
}

void z_sys_clock_lpm_enter(uint64_t max_lpm_time_us)
{
    /* Round down: waking up early is allowed, waking up late is not */
    uint64_t ticks = (max_lpm_time_us * lpm_tc_freq_hz) / USEC_PER_SEC;
    uint32_t retries = FT_TC_IS_CLEAR_RETRIES;

    lpm_load_ticks = (uint16_t)CLAMP(ticks, 1U, FT_TC_MAX_TICKS);
    lpm_alarm_fired = false;

    FT_TC->TCMR = lpm_load_ticks;
    ft_tc_ctrl_update(0U, TC_CU | TC_IF);
    NVIC_ClearPendingIRQ(FT_TC_IRQ);

    while (((FT_TC->TCCR & TC_IS) != 0U) && (retries-- > 0U))
    {
    }

    ft_tc_ctrl_update(0U, TC_IE);
}

uint64_t z_sys_clock_lpm_exit(void)
{
    /*
     * Only a TC wake-up is timed: one full period up to the underflow. The
     * partial period of an earlier wake-up can not be read back (TCCNTR).
     */
    bool expired = lpm_alarm_fired || ((FT_TC->TCCR & TC_IF) != 0U);
    uint32_t ticks = expired ? ((uint32_t)lpm_load_ticks + 1U) : 0U;

    ft_tc_ctrl_update(TC_IE, TC_IF);
    NVIC_ClearPendingIRQ(FT_TC_IRQ);

    return ((uint64_t)ticks * USEC_PER_SEC) / lpm_tc_freq_hz;
}
