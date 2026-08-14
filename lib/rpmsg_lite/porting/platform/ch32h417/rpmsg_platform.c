/*
 * Copyright 2024 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <stdio.h>
#include <string.h>

#include "rpmsg_platform.h"
#include "rpmsg_env.h"

#include "ch32h417.h"
#include "ch32h417_hsem.h"
#include "core_riscv.h"

#if defined(Core_V3F)
#include "FreeRTOS.h"
#include "task.h"
#endif

#if defined(RL_USE_ENVIRONMENT_CONTEXT) && (RL_USE_ENVIRONMENT_CONTEXT == 1)
#error "This RPMsg-Lite port requires RL_USE_ENVIRONMENT_CONTEXT set to 0"
#endif

/*
 * HSEM notification scheme:
 *   V3F -> V5F: V3F takes+releases HSEM_ID1, V5F gets HSEM interrupt
 *   V5F -> V3F: V5F takes+releases HSEM_ID2, V3F gets HSEM interrupt
 *
 * HSEM_ID0 is reserved for the dual-core boot/wakeup handshake.
 */

#if defined(Core_V3F)
#define RPMSG_HSEM_TX_ID  (HSEM_ID1)
#define RPMSG_HSEM_RX_ID  (HSEM_ID2)
#elif defined(Core_V5F)
#define RPMSG_HSEM_TX_ID  (HSEM_ID2)
#define RPMSG_HSEM_RX_ID  (HSEM_ID1)
#else
#error "Core not defined - define Core_V3F or Core_V5F"
#endif

static int32_t isr_counter     = 0;
static int32_t disable_counter = 0;
static void *platform_lock;
volatile uint32_t g_hsem_isr_count = 0;
volatile uint32_t g_debug_step     = 0;
#if defined(RL_USE_STATIC_API) && (RL_USE_STATIC_API == 1)
static LOCK_STATIC_CONTEXT platform_lock_static_ctxt;
#endif

/*=============================================================================
 * HSEM_Handler — interrupt entry
 *
 * V3F (FreeRTOS):
 *   HPE (hardware prologue/epilogue) disables interrupts on entry and
 *   restores them on mret. Do NOT call portDISABLE/ENABLE_INTERRUPTS()
 *   manually: doing so would re-enable MIE before FREE_INT_SP() restores
 *   the task stack, letting a pended Software_IRQn (context switch) fire
 *   while sp still points at the ISR stack — SW_Handler would then save
 *   the wrong sp into the TCB, causing a HardFault on task restore.
 *
 * V5F (Bare-Metal):
 *   Same reasoning — HPE handles interrupt masking.
 *===========================================================================*/

#if defined(Core_V3F)

void HSEM_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HSEM_Handler(void)
{
    GET_INT_SP();

    g_hsem_isr_count++;
    g_debug_step = 1;

    if (HSEM_GetITStatus(RPMSG_HSEM_RX_ID) != RESET)
    {
        g_debug_step = 2;
        HSEM_ClearITPendingBit(RPMSG_HSEM_RX_ID);
        g_debug_step = 3;
        env_isr(0);
        g_debug_step = 4;
        env_isr(1);
        g_debug_step = 5;
    }

    g_debug_step = 6;
    FREE_INT_SP();
}

#else  /* Core_V5F — bare-metal */

void HSEM_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HSEM_Handler(void)
{
    g_hsem_isr_count++;

    if (HSEM_GetITStatus(RPMSG_HSEM_RX_ID) != RESET)
    {
        HSEM_ClearITPendingBit(RPMSG_HSEM_RX_ID);
        env_isr(0);
        env_isr(1);
    }
}

#endif

static void platform_global_isr_disable(void)
{
    __disable_irq();
}

static void platform_global_isr_enable(void)
{
    __enable_irq();
}

int32_t platform_init_interrupt(uint32_t vector_id, void *isr_data)
{
    if (platform_lock != ((void *)0))
    {
        env_register_isr(vector_id, isr_data);

        env_lock_mutex(platform_lock);

        RL_ASSERT(0 <= isr_counter);
        if (isr_counter == 0)
        {
            NVIC_SetPriority(HSEM_IRQn, 5);
            NVIC_EnableIRQ(HSEM_IRQn);
        }
        isr_counter++;

        env_unlock_mutex(platform_lock);
        return 0;
    }
    else
    {
        return -1;
    }
}

int32_t platform_deinit_interrupt(uint32_t vector_id)
{
    if (platform_lock != ((void *)0))
    {
        env_lock_mutex(platform_lock);

        RL_ASSERT(0 < isr_counter);
        isr_counter--;
        if (isr_counter == 0)
        {
            NVIC_DisableIRQ(HSEM_IRQn);
        }

        env_unregister_isr(vector_id);

        env_unlock_mutex(platform_lock);
        return 0;
    }
    else
    {
        return -1;
    }
}

void platform_notify(uint32_t vector_id)
{
    switch (RL_GET_LINK_ID(vector_id))
    {
        case RL_PLATFORM_CH32H417_V3F_V5F_LINK_ID:
            HSEM_FastTake(RPMSG_HSEM_TX_ID);
            HSEM_ReleaseOneSem(RPMSG_HSEM_TX_ID, 0);
            return;

        default:
            return;
    }
}

void platform_time_delay(uint32_t num_msec)
{
    uint32_t loop;

    SystemAndCoreClockUpdate();
    loop = SystemCoreClock / 3U / 1000U * num_msec;

    while (loop > 0U)
    {
        __NOP();
        loop--;
    }
}

int32_t platform_in_isr(void)
{
    uint32_t mcause;
    __asm volatile("csrr %0, 0x342" : "=r"(mcause));
    return (mcause & 0x80000000U) ? 1 : 0;
}

int32_t platform_interrupt_enable(uint32_t vector_id)
{
    RL_ASSERT(0 < disable_counter);

    platform_global_isr_disable();
    disable_counter--;

    if (disable_counter == 0)
    {
        HSEM_ITConfig(RPMSG_HSEM_RX_ID, ENABLE);
        NVIC_EnableIRQ(HSEM_IRQn);
    }
    platform_global_isr_enable();
    return 0;
}

int32_t platform_interrupt_disable(uint32_t vector_id)
{
    RL_ASSERT(0 <= disable_counter);

    platform_global_isr_disable();
    if (disable_counter == 0)
    {
        NVIC_DisableIRQ(HSEM_IRQn);
        HSEM_ITConfig(RPMSG_HSEM_RX_ID, DISABLE);
    }
    disable_counter++;
    platform_global_isr_enable();
    return 0;
}

void platform_map_mem_region(uint32_t vrt_addr, uint32_t phy_addr, uint32_t size, uint32_t flags)
{
}

void platform_cache_all_flush_invalidate(void)
{
}

void platform_cache_disable(void)
{
}

void platform_cache_flush(void *data, uint32_t len)
{
}

void platform_cache_invalidate(void *data, uint32_t len)
{
}

uintptr_t platform_vatopa(void *addr)
{
    return ((uintptr_t)(char *)addr);
}

void *platform_patova(uintptr_t addr)
{
    return ((void *)(char *)addr);
}

int32_t platform_init(void)
{
    HSEM_ClearITPendingBit(RPMSG_HSEM_RX_ID);
    HSEM_ITConfig(RPMSG_HSEM_RX_ID, ENABLE);

#if defined(RL_USE_STATIC_API) && (RL_USE_STATIC_API == 1)
    if (0 != env_create_mutex(&platform_lock, 1, &platform_lock_static_ctxt))
#else
    if (0 != env_create_mutex(&platform_lock, 1))
#endif
    {
        return -1;
    }

    return 0;
}

int32_t platform_deinit(void)
{
    NVIC_DisableIRQ(HSEM_IRQn);
    HSEM_ITConfig(RPMSG_HSEM_RX_ID, DISABLE);
    HSEM_ClearITPendingBit(RPMSG_HSEM_RX_ID);

    env_delete_mutex(platform_lock);
    platform_lock = ((void *)0);
    return 0;
}
