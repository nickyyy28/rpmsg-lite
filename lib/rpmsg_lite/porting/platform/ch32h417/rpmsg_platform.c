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
#include "core_riscv.h"

#if defined(Core_V3F)
#include "FreeRTOS.h"
#include "task.h"
#endif

#if defined(RL_USE_ENVIRONMENT_CONTEXT) && (RL_USE_ENVIRONMENT_CONTEXT == 1)
#error "This RPMsg-Lite port requires RL_USE_ENVIRONMENT_CONTEXT set to 0"
#endif

/*
 * IPC notification scheme (IPC channel 0):
 *   V5F -> V3F: sets IPC bit 0, V3F has ENA bit 0 (receives interrupt)
 *   V3F -> V5F: sets IPC bit 1, V5F has ENA bit 1 (receives interrupt)
 *
 * This avoids the loopback problem where both cores would receive the same IPC interrupt.
 */

#if defined(Core_V3F)
/* V3F receive bit: bit 0 (set by V5F, received by V3F) */
#define IPC_RX_BIT  (0UL)
/* V3F transmit bit: bit 1 (set by V3F, received by V5F) */
#define IPC_TX_BIT  (1UL)
#elif defined(Core_V5F)
/* V5F receive bit: bit 1 (set by V3F, received by V5F) */
#define IPC_RX_BIT  (1UL)
/* V5F transmit bit: bit 0 (set by V5F, received by V3F) */
#define IPC_TX_BIT  (0UL)
#else
#error "Core not defined - define Core_V3F or Core_V5F"
#endif

static int32_t isr_counter     = 0;
static int32_t disable_counter = 0;
static void *platform_lock;
volatile uint32_t g_ipc_isr_count = 0;
#if defined(RL_USE_STATIC_API) && (RL_USE_STATIC_API == 1)
static LOCK_STATIC_CONTEXT platform_lock_static_ctxt;
#endif

/*=============================================================================
 * IPC_CH0_Handler — 中断入口
 *
 * V3F (FreeRTOS):
 *   必须使用 WCH-Interrupt-fast 属性 + GET_INT_SP()/FREE_INT_SP() 切换到
 *   FreeRTOS 中断栈（mscratch），否则在 ISR 中调用 xQueueSendFromISR 等
 *   FreeRTOS API 会破坏被中断任务的寄存器，导致调度器崩溃。
 *
 * V5F (Bare-Metal):
 *   裸机无 mscratch，直接用当前栈即可。
 *
 * 两者都需要在清 flag 后重新写 ENA，因为 AutoEN 会在中断触发后自动清 ENA。
 *===========================================================================*/

#if defined(Core_V3F)

void IPC_CH0_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void IPC_CH0_Handler(void)
{
    GET_INT_SP();
    portDISABLE_INTERRUPTS();

    g_ipc_isr_count++;

    uint32_t flags = IPC->ISR;
    if ((flags & (1UL << IPC_RX_BIT)) != 0UL)
    {
        IPC->CLR  = (1UL << IPC_RX_BIT);
        IPC->ENA |= (1UL << IPC_RX_BIT);   /* AutoEN 会清 ENA，需重新使能 */
        env_isr(0);
        env_isr(1);
    }

    portENABLE_INTERRUPTS();
    FREE_INT_SP();
}

#else  /* Core_V5F — 裸机，无需特殊属性 */

void IPC_CH0_Handler(void)
{
    g_ipc_isr_count++;

    uint32_t flags = IPC->ISR;
    if ((flags & (1UL << IPC_RX_BIT)) != 0UL)
    {
        IPC->CLR  = (1UL << IPC_RX_BIT);
        IPC->ENA |= (1UL << IPC_RX_BIT);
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
            NVIC_SetPriority(IPC_CH0_IRQn, 5);
            NVIC_EnableIRQ(IPC_CH0_IRQn);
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
            NVIC_DisableIRQ(IPC_CH0_IRQn);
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
            /* Write our transmit bit to notify the other core */
            IPC->SET = (1UL << IPC_TX_BIT);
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
    __asm volatile("csrr %0, 0x341" : "=r"(mcause));
    return (mcause & 0x80000000U) ? 1 : 0;
}

int32_t platform_interrupt_enable(uint32_t vector_id)
{
    RL_ASSERT(0 < disable_counter);

    platform_global_isr_disable();
    disable_counter--;

    if (disable_counter == 0)
    {
        /* Enable IPC interrupt for our receive bit */
        IPC->ENA |= (1UL << IPC_RX_BIT);
        NVIC_EnableIRQ(IPC_CH0_IRQn);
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
        NVIC_DisableIRQ(IPC_CH0_IRQn);
        IPC->ENA &= ~(1UL << IPC_RX_BIT);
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
    /*
     * Only V3F configures the shared IPC peripheral.
     * V5F skips IPC_Init — the shared CTLR is already set up and locked by V3F.
     *
     * TxCID=1 (V5F), RxCID=0 (V3F) matches the WCH EVT IPC example:
     *   - V5F SET writes generate ISR on V3F (bit 0)
     *   - V3F SET writes generate ISR on V5F (bit 1)
     */
#if defined(Core_V3F)
    IPC_InitTypeDef ipc_init;
    IPC_StructInit(&ipc_init);
    ipc_init.IPC_CH = IPC_CH0;
    ipc_init.TxCID = IPC_TxCID1;
    ipc_init.RxCID = IPC_RxCID0;
    ipc_init.TxIER = ENABLE;
    ipc_init.RxIER = ENABLE;
    ipc_init.AutoEN = ENABLE;
    IPC_Init(&ipc_init);
    IPC_CH0_Lock();
#endif

    /* Only clear our own RX bit — do NOT clear the other core's pending bit */
    IPC->CLR = (1UL << IPC_RX_BIT);

    /* Use |= to avoid overwriting the other core's ENA bit */
    IPC->ENA |= (1UL << IPC_RX_BIT);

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
    NVIC_DisableIRQ(IPC_CH0_IRQn);

    IPC->ENA &= ~(1UL << IPC_RX_BIT);
    IPC->CLR = (1UL << IPC_RX_BIT);

    env_delete_mutex(platform_lock);
    platform_lock = ((void *)0);
    return 0;
}
