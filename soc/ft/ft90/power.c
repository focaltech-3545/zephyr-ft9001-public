/*
 * Copyright (c) 2025 Focaltech Systems CO.,Ltd
 * SPDX-License-Identifier: Apache-2.0
 */

#include "eport_drv.h"
#include "lowpower_drv.h"
#include "trng_drv.h"
#include <core_cm4.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/pm.h>
#include <zephyr/sys/clock.h>
#include <zephyr/types.h>

LOG_MODULE_REGISTER(soc_power, CONFIG_SOC_LOG_LEVEL);

static void ft_enter_sleep_prepare();

/* Set when LP_LowpowerIn() was actually entered, so exit only undoes what was done */
static bool ft_deep_sleep_entered;

/*
 * Deep sleep (SLEEPDEEP + LP_LowpowerIn) stops SysTick.
 *
 * With a low-power companion (system_timer_lpm.c), the TC wakes the CPU for
 * the next kernel timeout and the elapsed time is compensated on exit, so
 * deep sleep is always allowed.
 *
 * Without one, the SysTick driver keeps SysTick enabled whenever a finite
 * kernel timeout is pending and only disables it for an idle-forever wait,
 * so SysTick being enabled means deep sleep must be avoided.
 */
static bool ft_systick_timeout_pending(void)
{
#ifdef CONFIG_SYSTEM_TIMER_LPM_COMPANION_NONE
    return (SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) != 0;
#else
    return false;
#endif
}

static void ft_pm_enter_deep_sleep_inner(bool enable)
{

#ifdef CONFIG_CROS_EC_RW
    if(enable){
        if (ft_systick_timeout_pending())
        {
            /* Plain WFI sleep: SysTick keeps running and wakes the CPU */
            ft_deep_sleep_entered = false;
            SCB->SCR &= ~(SCB_SCR_SLEEPDEEP_Msk);
            k_cpu_idle();
            return;
        }

        ft_deep_sleep_entered = true;
        SCB->SCR |= (SCB_SCR_SLEEPDEEP_Msk);
        ft_enter_sleep_prepare();

    }else{
        if (ft_deep_sleep_entered)
        {
            /* Interrupts are still masked (PRIMASK): restore the clocks
             * before any ISR or thread runs */
            void ft_sys_wake_up(void);

            ft_deep_sleep_entered = false;
            ft_sys_wake_up();
            LP_LowpowerOut();
            random_init();
        }
    }
#endif
}

typedef void(*SSID_FUNC)(char);
void HAL_Enable_Four_Line_Mode(unsigned char ssi_id)
{
    uint32_t Enable_Four_Line_Mode[43] = { 
                0x4601b53f, 0x4d242200, 0xcd38447d, 0x4502e9cd, 
                0x1e4b9301, 0xf854ac01, 0xf3ef0023, 0x461a8310, 
                0xf101b672, 0x2401030f, 0xf303fa04, 0x0413f101, 
                0x40a52501, 0x4c19432b, 0x439c6be4, 0x63dc4b17, 
                0x93006a83, 0x60832300, 0x30f4f8d0, 0x0303f003, 
                0x6803b96b, 0x0340f403, 0x1f00f5b3, 0x6803d007, 
                0x0340f423, 0x68036003, 0x0300f443, 0x23016003, 
                0xf1016083, 0x2401030f, 0xf303fa04, 0x0413f101, 
                0x40a52501, 0x4c05432b, 0x43236be4, 0x63e34c03, 
                0x8810f382, 0x0000bd3f, 0x00000094, 0x40001000, 
                0x13000000, 0x17000000, 0x1b000000, };

    SSID_FUNC ssid_func = (SSID_FUNC)((unsigned int)Enable_Four_Line_Mode | 0x1);

    ssid_func(ssi_id);
}
static void ft_enter_sleep_prepare()
{

#ifdef CONFIG_CROS_EC_RW
        random_deinit();
        
        HAL_Enable_Four_Line_Mode(1);
        LP_LowpowerIn();

        /*
         * Any interrupt wakes the WFI, but PRIMASK keeps it pending until
         * pm_state_exit_post_ops() restored the clocks. With k_cpu_idle()
         * the ISRs ran first, on the unrestored clock source (the exit post
         * ops ran from the ISR wrapper, LP_LowpowerOut() only), and kept
         * interrupting ft_sys_wake_up() while it switched the oscillator and
         * the XIP flash clock.
         */
        __disable_irq();
        __set_BASEPRI(0);
        __ISB();
        __DSB();
        __WFI();
#endif
}

/* Power state manage */

void pm_state_set(enum pm_state state, uint8_t substate_id)
{
    ARG_UNUSED(substate_id);

    switch (state)
    {

    case PM_STATE_SUSPEND_TO_IDLE:
        ft_pm_enter_deep_sleep_inner(true);
        break;
    case PM_STATE_STANDBY:

        break;
    case PM_STATE_SOFT_OFF:

        break;
    default:
        //LOG_DBG("Unsupported power state %u", state);
        break;
    }
}

/* Exit low-power mode */
void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
    ARG_UNUSED(state);
    ARG_UNUSED(substate_id);

    switch (state)
    {
    case PM_STATE_SUSPEND_TO_IDLE:
        ft_pm_enter_deep_sleep_inner(false);

        break;
    default:
        break;
    }
    /* irq_unlock() only clears BASEPRI, PRIMASK was set before the WFI */
    __enable_irq();
    irq_unlock(0);
}
