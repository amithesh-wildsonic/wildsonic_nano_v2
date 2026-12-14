/* SPDX-License-Identifier: Apache-2.0 */
#include "rtc_sleep.h"
#include "rtc_calendar.h"
#include "scheduler.h"
#include "recorder.h"
#include "psram_is66wvs.h"
#include "console.h"
#include "ble_comm.h"
#include "retained_reboot.h"
#include "wildsonic_trace.h"
#include "main.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/timer/system_timer.h>

#if defined(CONFIG_SOC_SERIES_STM32L4X) || defined(CONFIG_SOC_SERIES_STM32WBX)

#include <soc.h>
#include <stm32_ll_pwr.h>
#include <stm32_ll_rcc.h>
#include <stm32_ll_rtc.h>
#include <stm32_ll_exti.h>
#include <stm32_ll_cortex.h>
#include <stm32_ll_gpio.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_system.h>
#include <stm32_ll_usart.h>

/* Forward declaration of Zephyr STM32 clock control restoration function */
extern int stm32_clock_control_init(const struct device *dev);

static struct k_sem rtc_wake_sem;
static volatile bool rtc_timer_active = false;
static bool rtc_initialized = false;
static volatile bool user_button_pressed = false;
static volatile enum rtc_wake_source last_wake_source = RTC_WAKE_NONE;

#if defined(CONFIG_SOC_SERIES_STM32WBX)
#define RTC_WKUP_EXTI_LINE LL_EXTI_LINE_19
#else
#define RTC_WKUP_EXTI_LINE LL_EXTI_LINE_20
#endif

static inline void rtc_access_enable(void)
{
#if defined(LL_APB1_GRP1_PERIPH_PWR)
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
#endif
#if defined(LL_APB1_GRP1_PERIPH_RTCAPB)
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_RTCAPB);
#endif
	LL_PWR_EnableBkUpAccess();
}

static inline void rtc_write_protect_disable(void)
{
	rtc_access_enable();
	LL_RTC_DisableWriteProtection(RTC);
}

static inline void rtc_write_protect_enable(void)
{
	LL_RTC_EnableWriteProtection(RTC);
}

static void rtc_wkup_isr(const void *arg)
{
	ARG_UNUSED(arg);

	rtc_access_enable();

	/* Clear RTC Wakeup Timer Flag (WUTF) */
	LL_RTC_DisableWriteProtection(RTC);
	LL_RTC_ClearFlag_WUT(RTC);
	LL_RTC_EnableWriteProtection(RTC);

	/* Clear EXTI Line 20 pending bit */
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);

	if (!rtc_timer_active) {
		/* Unexpected or stale wake event (e.g. from prior boot): do not notify scheduler */
		return;
	}

	rtc_timer_active = false;
	last_wake_source = RTC_WAKE_TIMER;
	k_sem_give(&rtc_wake_sem);
}

enum rtc_wake_source rtc_sleep_get_last_wake_source(void)
{
	return last_wake_source;
}

int rtc_sleep_init(void)
{
	if (rtc_initialized) {
		return 0;
	}
	k_sem_init(&rtc_wake_sem, 0, 1);

	/* Enable RTC peripheral clock and Backup Domain write access */
	rtc_access_enable();

	/* Startup cleanup of any previously armed RTC wakeup timer from prior boot/reset */
	LL_RTC_DisableWriteProtection(RTC);
	if (LL_RTC_WAKEUP_IsEnabled(RTC)) {
		LL_RTC_WAKEUP_Disable(RTC);
	}
	LL_RTC_DisableIT_WUT(RTC);

	uint32_t wutwf_to = 10000;
	while (!LL_RTC_IsActiveFlag_WUTW(RTC) && --wutwf_to) {
		k_busy_wait(10);
	}
	LL_RTC_ClearFlag_WUT(RTC);
	LL_RTC_EnableWriteProtection(RTC);

	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);
	NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
	k_sem_reset(&rtc_wake_sem);
	rtc_timer_active = false;
	last_wake_source = RTC_WAKE_NONE;

	/* Enable RTC clock source if not already running */
	if (!LL_RCC_IsEnabledRTC() ||
	    (LL_RCC_GetRTCClockSource() == LL_RCC_RTC_CLKSOURCE_NONE)) {
		/* Attempt LSE initialization with bounded timeout */
		if (!LL_RCC_LSE_IsReady()) {
			LL_RCC_LSE_Enable();
			uint32_t lse_to = 50000;
			while (!LL_RCC_LSE_IsReady() && --lse_to) {
				k_busy_wait(10);
			}
		}

		if (LL_RCC_LSE_IsReady()) {
			LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSE);
		} else {
#if defined(CONFIG_SOC_SERIES_STM32WBX)
			LL_RCC_LSI1_Enable();
			uint32_t lsi_to = 10000;
			while (!LL_RCC_LSI1_IsReady() && --lsi_to) {
				k_busy_wait(10);
			}
			if (!LL_RCC_LSI1_IsReady()) {
				TRACE("LSI1 startup timeout; RTC init failed");
				return -ETIMEDOUT;
			}
			LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSI);
#else
			LL_RCC_LSI_Enable();
			uint32_t lsi_to = 10000;
			while (!LL_RCC_LSI_IsReady() && --lsi_to) {
				k_busy_wait(10);
			}
			if (!LL_RCC_LSI_IsReady()) {
				TRACE("LSI startup timeout; RTC init failed");
				return -ETIMEDOUT;
			}
			LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSI);
#endif
		}
		LL_RCC_EnableRTC();
	}

	/* Verify RTC is running */
	if (!LL_RCC_IsEnabledRTC()) {
		TRACE("Failed to enable RTC peripheral");
		return -EIO;
	}

	/* Disable RTC write protection to configure prescalers */
	LL_RTC_DisableWriteProtection(RTC);

	/* Configure prescalers if not already initialized (Asynch 127, Synch 255 for 32.768 kHz -> 1 Hz ck_spre) */
	if (!LL_RTC_IsActiveFlag_INITS(RTC)) {
		LL_RTC_EnableInitMode(RTC);
		uint32_t init_to = 10000;
		while (!LL_RTC_IsActiveFlag_INIT(RTC) && --init_to) {
			k_busy_wait(10);
		}
		if (init_to == 0) {
			LL_RTC_EnableWriteProtection(RTC);
			TRACE("RTC INIT timeout in rtc_sleep_init");
			return -ETIMEDOUT;
		}
		LL_RTC_SetAsynchPrescaler(RTC, 127);
		LL_RTC_SetSynchPrescaler(RTC, 255);
		LL_RTC_DisableInitMode(RTC);
	}
	LL_RTC_EnableWriteProtection(RTC);

	/* Configure EXTI Line 20 for RTC Wakeup (Interrupt, Event, Rising Edge) */
	LL_EXTI_EnableIT_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_EnableEvent_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_EnableRisingTrig_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);

	/* Connect and enable NVIC interrupt for RTC_WKUP_IRQn */
	IRQ_CONNECT(RTC_WKUP_IRQn, 1, rtc_wkup_isr, NULL, 0);
	irq_enable(RTC_WKUP_IRQn);

	/* Configure User Button B1 (PC13) as GPIO input, but STRICTLY DISABLE it as a wake source */
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC);
	LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_13, LL_GPIO_MODE_INPUT);
	LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_13, LL_GPIO_PULL_UP);

#if defined(LL_APB2_GRP1_PERIPH_SYSCFG)
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
#endif
	LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTC, LL_SYSCFG_EXTI_LINE13);
	LL_EXTI_DisableEvent_0_31(LL_EXTI_LINE_13);
	LL_EXTI_DisableIT_0_31(LL_EXTI_LINE_13);
	LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_13);

	/* Disable all STM32 PWR wakeup pins (WKUP1..WKUP5) */
	LL_PWR_DisableWakeUpPin(LL_PWR_WAKEUP_PIN1 | LL_PWR_WAKEUP_PIN2 | LL_PWR_WAKEUP_PIN3 |
	                        LL_PWR_WAKEUP_PIN4 | LL_PWR_WAKEUP_PIN5);
	LL_PWR_ClearFlag_WU();

	rtc_initialized = true;
	return 0;
}

int rtc_sleep_arm(uint32_t seconds)
{
	if (!rtc_initialized) {
		int ret = rtc_sleep_init();
		if (ret) {
			return ret;
		}
	}

	if (seconds == 0) {
		return 0;
	}
	if (seconds > 65535) {
		seconds = 65535;
	}

	/* Reset wakeup semaphore */
	k_sem_reset(&rtc_wake_sem);

	/* Enable Power Controller clock and Backup Domain write access */
	rtc_write_protect_disable();

	/* Disable Wakeup Timer only if it was enabled */
	if (LL_RTC_WAKEUP_IsEnabled(RTC)) {
		LL_RTC_WAKEUP_Disable(RTC);
	}

	/* Wait until WUTWF (Wakeup Timer Write Flag) is set (takes up to 2 RTCCLK cycles) */
	uint32_t to = 10000;
	while (!LL_RTC_IsActiveFlag_WUTW(RTC) && --to) {
		k_busy_wait(10);
	}
	if (to == 0) {
		rtc_write_protect_enable();
		TRACE("RTC WUTWF timeout (ISR=0x%08X, CR=0x%08X)",
		      (unsigned int)RTC->ISR, (unsigned int)RTC->CR);
		return -ETIMEDOUT;
	}

	/* Set clock to ck_spre (1 Hz synchronous prescaler clock) */
	LL_RTC_WAKEUP_SetClock(RTC, LL_RTC_WAKEUPCLOCK_CKSPRE);

	/* Set auto-reload value (period = Value + 1 seconds) */
	LL_RTC_WAKEUP_SetAutoReload(RTC, seconds - 1);

	/* Clear pending flags */
	LL_RTC_ClearFlag_WUT(RTC);
	LL_EXTI_EnableIT_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_EnableRisingTrig_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);

	/* Enable Wakeup Timer interrupt and timer itself */
	LL_RTC_EnableIT_WUT(RTC);
	LL_RTC_WAKEUP_Enable(RTC);

	/* Re-enable write protection */
	rtc_write_protect_enable();

	/* Verify timer is armed */
	if (!LL_RTC_WAKEUP_IsEnabled(RTC)) {
		TRACE("RTC WUT arm failed (CR=0x%08X)", (unsigned int)RTC->CR);
		return -EIO;
	}

	rtc_timer_active = true;
	TRACE_RAW_TEST("[TEST] RTC_WUT_ARMED: duration=%u s\n", seconds);
	return 0;
}

void rtc_sleep_disarm(void)
{
	rtc_write_protect_disable();
	LL_RTC_WAKEUP_Disable(RTC);
	LL_RTC_DisableIT_WUT(RTC);
	LL_RTC_ClearFlag_WUT(RTC);
	rtc_write_protect_enable();
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);
	NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
	rtc_timer_active = false;
}

int rtc_sleep_enter_stop2(uint32_t seconds)
{
	if (seconds == 0) {
		return 0;
	}

	if (!rtc_initialized) {
		int ret = rtc_sleep_init();
		if (ret) {
			return ret;
		}
	}

	if (recorder_is_abort_requested()) {
		last_wake_source = RTC_WAKE_CONSOLE_ABORT;
		return -EINTR;
	}

	/* Arm RTC Wakeup Timer */
	int rc = rtc_sleep_arm(seconds);
	if (rc != 0) {
		return rc;
	}
	if (!LL_RTC_WAKEUP_IsEnabled(RTC)) {
		TRACE("Stop 2 aborted: RTC Wakeup Timer not armed (CR=0x%08X)",
		      (unsigned int)RTC->CR);
		rtc_sleep_disarm();
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_FAIL);
		return -EIO;
	}

	user_button_pressed = false;
	last_wake_source = RTC_WAKE_NONE;

#if defined(CONFIG_SOC_SERIES_STM32L4X)
	/* Ensure User LED (LD2 / PA5) is completely OFF */
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_OUTPUT);
	LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_5);

	/* Flush USART2 transmit buffer before entering Stop 2 so no characters are lost */
	bool usart_ue = (USART2->CR1 & USART_CR1_UE) != 0;
	bool usart_te = (USART2->CR1 & USART_CR1_TE) != 0;

	if (usart_ue && usart_te) {
		uint32_t uart_flush_start_ms = k_uptime_get_32();
		while (!LL_USART_IsActiveFlag_TC(USART2)) {
			if ((uint32_t)(k_uptime_get_32() - uart_flush_start_ms) >= 1000U) {
				TRACE("USART2 TC timeout before Stop2 (ISR=0x%08X)",
				      (unsigned int)USART2->ISR);
				rtc_sleep_disarm();
				return -ETIMEDOUT;
			}
			k_busy_wait(10);
		}
	}
#endif

	TRACE_RAW_TEST("[TEST] STOP2_ENTERED\n");
	retained_reboot_set_reason(REBOOT_REASON_SLEEP_WAKE_RTC);
	wildsonic_trace_set_async(false);
	wildsonic_trace_flush();
	rc = main_usb_suspend_for_sleep();
	if (rc != 0) {
		wildsonic_trace_set_async(true);
		rtc_sleep_disarm();
		TRACE("Stop 2 aborted: USB suspend failed (%d)", rc);
		return rc;
	}

	/*
	 * =========================================================================
	 * STRICT RTC-ONLY WAKE SOURCE ENFORCEMENT
	 * =========================================================================
	 * 1. Suspend console UART RX interrupts and ring buffer.
	 * 2. Disable USART2 wake-from-stop and interrupts so UART RX cannot wake MCU.
	 * 3. Disable all STM32 PWR wakeup pins (WKUP1..WKUP5).
	 * 4. Mask all EXTI lines except RTC Wakeup Timer EXTI line.
	 * 5. Mask all NVIC interrupts except RTC_WKUP_IRQn.
	 * 6. Suspend SysTick.
	 * =========================================================================
	 */
	console_async_suspend();
	ble_comm_suspend();
#if defined(CONFIG_SOC_SERIES_STM32L4X)
	LL_USART_DisableInStopMode(USART2);
	LL_USART_DisableIT_WKUP(USART2);
	LL_USART_ClearFlag_WKUP(USART2);
	LL_USART_ClearFlag_ORE(USART2);
	LL_USART_ClearFlag_FE(USART2);
	LL_USART_ClearFlag_NE(USART2);
	LL_USART_ClearFlag_PE(USART2);
	LL_USART_ClearFlag_IDLE(USART2);

	if (LL_USART_IsActiveFlag_RXNE(USART2)) {
		(void)USART2->RDR;
	}
#endif

	LL_PWR_DisableWakeUpPin(LL_PWR_WAKEUP_PIN1 | LL_PWR_WAKEUP_PIN2 | LL_PWR_WAKEUP_PIN3 |
	                        LL_PWR_WAKEUP_PIN4 | LL_PWR_WAKEUP_PIN5);
	LL_PWR_ClearFlag_WU();

	/* Save active EXTI configuration */
	uint32_t saved_exti_imr1 = EXTI->IMR1;
	uint32_t saved_exti_emr1 = EXTI->EMR1;
	uint32_t saved_exti_imr2 = EXTI->IMR2;
	uint32_t saved_exti_emr2 = EXTI->EMR2;

#if defined(CONFIG_WAKE_FOR_SERVICE_GPIO)
	/* Configure PC13 (B1 button) for technician service interrupt */
#if defined(LL_APB2_GRP1_PERIPH_SYSCFG)
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
#endif
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC);
	LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_13, LL_GPIO_MODE_INPUT);
	LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_13, LL_GPIO_PULL_NO);
	LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTC, LL_SYSCFG_EXTI_LINE13);

	/* Enable EXTI Line 20 (RTC Wakeup) and EXTI Line 13 (PC13 User Button / Technician Wake) */
	EXTI->IMR1 = RTC_WKUP_EXTI_LINE | LL_EXTI_LINE_13;
	EXTI->EMR1 = 0;
	EXTI->IMR2 = 0;
	EXTI->EMR2 = 0;
	LL_EXTI_EnableRisingTrig_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_EnableFallingTrig_0_31(LL_EXTI_LINE_13);
	LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_13);

	/* Save active NVIC interrupt enable configuration */
	uint32_t saved_nvic_iser[3];
	saved_nvic_iser[0] = NVIC->ISER[0];
	saved_nvic_iser[1] = NVIC->ISER[1];
	saved_nvic_iser[2] = NVIC->ISER[2];

	/* Disable other NVIC interrupts during WFI except RTC_WKUP_IRQn (IRQ 3) and EXTI15_10_IRQn (IRQ 40) */
	NVIC->ICER[0] = 0xFFFFFFFF & ~(1UL << (RTC_WKUP_IRQn & 0x1F));
	NVIC->ICER[1] = 0xFFFFFFFF & ~(1UL << ((EXTI15_10_IRQn - 32) & 0x1F));
	NVIC->ICER[2] = 0xFFFFFFFF;

	NVIC->ISER[0] = (1UL << (RTC_WKUP_IRQn & 0x1F));
	NVIC->ISER[1] = (1UL << ((EXTI15_10_IRQn - 32) & 0x1F));

	/* Target only RTC_WKUP_IRQn and EXTI15_10_IRQn pending state; do not wipe unrelated peripheral events! */
	NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
	NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
#else
	/* Strictly mask all EXTI lines except Line 20 (RTC Wakeup) */
	EXTI->IMR1 = RTC_WKUP_EXTI_LINE;
	EXTI->EMR1 = 0;
	EXTI->IMR2 = 0;
	EXTI->EMR2 = 0;
	LL_EXTI_EnableRisingTrig_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);

	/* User Button EXTI 13 explicitly disabled */
	LL_EXTI_DisableEvent_0_31(LL_EXTI_LINE_13);
	LL_EXTI_DisableIT_0_31(LL_EXTI_LINE_13);

	/* Save active NVIC interrupt enable configuration */
	uint32_t saved_nvic_iser[3];
	saved_nvic_iser[0] = NVIC->ISER[0];
	saved_nvic_iser[1] = NVIC->ISER[1];
	saved_nvic_iser[2] = NVIC->ISER[2];

	/* Disable other NVIC interrupts during WFI except RTC_WKUP_IRQn (IRQ 3) */
	NVIC->ICER[0] = 0xFFFFFFFF & ~(1UL << (RTC_WKUP_IRQn & 0x1F));
	NVIC->ICER[1] = 0xFFFFFFFF;
	NVIC->ICER[2] = 0xFFFFFFFF;

	NVIC->ISER[0] = (1UL << (RTC_WKUP_IRQn & 0x1F));

	/* Target only RTC_WKUP_IRQn pending state; do not wipe unrelated peripheral events! */
	NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
#endif

	/* Suspend SysTick to prevent kernel tick interrupts during Stop 2 */
	uint32_t saved_systick_ctrl = SysTick->CTRL;
	SysTick->CTRL &= ~(SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk);
	SCB->ICSR |= SCB_ICSR_PENDSTCLR_Msk;
	SCB->ICSR |= SCB_ICSR_PENDSVCLR_Msk;

	/* Prevent ST-Link/debugger disconnect and hardware NRST assert during Stop 2 */
#if defined(DBGMCU_CR_DBG_STOP)
	DBGMCU->CR |= DBGMCU_CR_DBG_STOP;
#endif

	/* Configure STM32L4 Power controller for Stop 2 Mode */
	rtc_access_enable();
	LL_PWR_ClearFlag_WU();
#if STM32_SYSCLK_SRC_MSI
	LL_RCC_SetClkAfterWakeFromStop(LL_RCC_STOP_WAKEUPCLOCK_MSI);
#else
	LL_RCC_SetClkAfterWakeFromStop(LL_RCC_STOP_WAKEUPCLOCK_HSI);
#endif
#ifdef PWR_CR1_RRSTP
	LL_PWR_DisableSRAM3Retention();
#endif
	LL_PWR_SetPowerMode(LL_PWR_MODE_STOP2);

	/* Enable Cortex-M4 Deep Sleep (sets SCB->SCR SLEEPDEEP bit) */
	LL_LPM_EnableDeepSleep();

#if defined(CONFIG_SOC_SERIES_STM32L4X)
	/* Ensure all UART console bits are completely transmitted before clocks freeze in Stop 2
	 * Uses DWT cycle counter timeout to prevent infinite hang if UART TX is faulted. */
	uint32_t tc_start_cyc = k_cycle_get_32();
	while (!LL_USART_IsActiveFlag_TC(USART2)) {
		if ((uint32_t)(k_cycle_get_32() - tc_start_cyc) > (SystemCoreClock / 10U)) { /* 100 ms timeout */
			break;
		}
	}
#endif

	/*
	 * =========================================================================
	 * ENTER STM32L476 STOP 2 LOW-POWER MODE
	 * =========================================================================
	 */
	struct rtc_calendar_time pre_sleep_cal = {0};
	time_t pre_sleep_epoch = 0;
	if (rtc_calendar_get(&pre_sleep_cal) == 0 && rtc_calendar_is_valid()) {
		pre_sleep_epoch = scheduler_calendar_to_epoch(&pre_sleep_cal);
	}

	__disable_irq();
	bool pre_wake_event = (LL_RTC_IsActiveFlag_WUT(RTC) != 0) ||
	                      (NVIC_GetPendingIRQ(RTC_WKUP_IRQn) != 0) ||
	                      (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_13) != 0);
	if (!pre_wake_event) {
		__DSB();
		__WFI();
		__ISB();
	}

	/*
	 * =========================================================================
	 * WAKE-UP SEQUENCE FROM STOP 2 MODE (STRICT RTC WAKE RECOVERY)
	 * Inspect hardware status BEFORE enabling interrupts or taking any ISR!
	 * =========================================================================
	 */
	bool exti13_flag = (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_13) != 0);
	bool rtc_wut_flag = (LL_RTC_IsActiveFlag_WUT(RTC) != 0);
	bool exti20_flag = (LL_EXTI_IsActiveFlag_0_31(RTC_WKUP_EXTI_LINE) != 0);
	bool nvic_rtc_flag = (NVIC_GetPendingIRQ(RTC_WKUP_IRQn) != 0);

	uint32_t exti_pr1_snap = EXTI->PR1;
	uint32_t pwr_sr1_snap = PWR->SR1;

	/* Clear SLEEPDEEP bit in Cortex-M4 SCR */
	LL_LPM_EnableSleep();

	/* Re-enable PWR clock and Backup domain access after Stop 2 */
	rtc_access_enable();

	/* Determine wake status from snapshotted flags BEFORE enabling interrupts */
	int wake_rc = 0;
	if (exti13_flag) {
		LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_13);
		last_wake_source = RTC_WAKE_USER_BUTTON;
		wake_rc = -EINTR;
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_WAKE_GPIO);
	} else if (rtc_wut_flag || exti20_flag || nvic_rtc_flag || pre_wake_event || (last_wake_source == RTC_WAKE_TIMER)) {
		last_wake_source = RTC_WAKE_TIMER;
		wake_rc = 0;
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_WAKE_RTC);
	} else {
		last_wake_source = RTC_WAKE_NONE;
		wake_rc = -EIO;
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_FAIL);
	}

	/* Restore the board-configured system clock before enabling interrupts. */
	int clk_ret = stm32_clock_control_init(NULL);
	bool clk_restore_fail = (clk_ret != 0);
	if (clk_restore_fail) {
		wake_rc = -EIO;
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_FAIL);
	}

	/* Enable interrupts after restoring the configured system clock. */
	__enable_irq();

	/* Restore SysTick and compensate kernel uptime ticks from RTC calendar delta */
	SysTick->CTRL = saved_systick_ctrl;
	uint32_t actual_sleep_sec = seconds;
	struct rtc_calendar_time post_sleep_cal = {0};
	if (pre_sleep_epoch > 0 && rtc_calendar_get(&post_sleep_cal) == 0 && rtc_calendar_is_valid()) {
		time_t post_sleep_epoch = scheduler_calendar_to_epoch(&post_sleep_cal);
		if (post_sleep_epoch >= pre_sleep_epoch) {
			actual_sleep_sec = (uint32_t)(post_sleep_epoch - pre_sleep_epoch);
		}
	}
	seconds = actual_sleep_sec;
	if (seconds > 0) {
		uint64_t elapsed_ticks = (uint64_t)seconds * CONFIG_SYS_CLOCK_TICKS_PER_SEC;
		while (elapsed_ticks > 0) {
			uint32_t chunk_ticks = (elapsed_ticks > (UINT32_MAX / 4))
			                           ? (UINT32_MAX / 4)
			                           : (uint32_t)elapsed_ticks;
			sys_clock_announce(chunk_ticks);
			elapsed_ticks -= chunk_ticks;
		}
	}

	/* Restore NVIC interrupt enable configuration */
	NVIC->ISER[0] = saved_nvic_iser[0];
	NVIC->ISER[1] = saved_nvic_iser[1];
	NVIC->ISER[2] = saved_nvic_iser[2];

	/* Restore EXTI mask configuration */
	EXTI->IMR1 = saved_exti_imr1;
	EXTI->EMR1 = saved_exti_emr1;
	EXTI->IMR2 = saved_exti_imr2;
	EXTI->EMR2 = saved_exti_emr2;

	int usb_restore_rc = main_usb_resume_after_sleep();
	if (usb_restore_rc != 0) {
		TRACE("USB resume after Stop 2 failed: %d", usb_restore_rc);
		wake_rc = -EIO;
		retained_reboot_set_reason(REBOOT_REASON_SLEEP_FAIL);
	}

	/* Restore console UART RX interrupts after Stop 2 wakeup */
	console_async_resume();
	ble_comm_resume();
	if (last_wake_source == RTC_WAKE_USER_BUTTON) {
		TRACE_TEST("Service wake: GPIO PC13");
	}
	/* Emit wake milestones cleanly only after system clocks and UART are 100% operational */
	TRACE_RAW_TEST("[TEST] STOP2_EXITED\n");
	if (last_wake_source == RTC_WAKE_TIMER) {
		TRACE_RAW_TEST("[TEST] RTC_WAKE_ISR\n");
	}
	if (!clk_restore_fail) {
		TRACE_RAW_TEST("[TEST] CLOCKS_RESTORED\n");
	}
	TRACE_RAW_TEST("[TEST] UART_RESTORED\n");
	if (last_wake_source == RTC_WAKE_NONE) {
		TRACE("Unexpected Stop 2 wake (PR1=0x%08X, SR1=0x%08X)",
		      exti_pr1_snap, pwr_sr1_snap);
	}
	if (clk_restore_fail) {
		TRACE("Stop 2 clock restore failed (%d, src=0x%02X)",
		      clk_ret, (unsigned int)LL_RCC_GetSysClkSource());
	}

	/* Disarm RTC Wakeup Timer and clear pending flags */
	rtc_sleep_disarm();
	rtc_write_protect_disable();
	LL_RTC_ClearFlag_WUT(RTC);
	rtc_write_protect_enable();
	LL_EXTI_ClearFlag_0_31(RTC_WKUP_EXTI_LINE);
	LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_13);
	NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
	LL_PWR_ClearFlag_WU();

	return wake_rc;
}

int rtc_sleep_wait(uint32_t timeout_seconds)
{
	return rtc_sleep_enter_stop2(timeout_seconds);
}

#else /* !CONFIG_SOC_SERIES_STM32L4X */

enum rtc_wake_source rtc_sleep_get_last_wake_source(void) { return RTC_WAKE_NONE; }
int rtc_sleep_init(void) { return 0; }
int rtc_sleep_arm(uint32_t seconds) { ARG_UNUSED(seconds); return 0; }
void rtc_sleep_disarm(void) { }
int rtc_sleep_enter_stop2(uint32_t seconds)
{
	if (seconds == 0) return 0;
	k_sleep(K_SECONDS(seconds));
	return 0;
}
int rtc_sleep_wait(uint32_t timeout_seconds)
{
	if (timeout_seconds == 0) return 0;
	for (uint32_t s = 0; s < timeout_seconds; s++) {
		if (recorder_is_abort_requested()) {
			return -EINTR;
		}
		k_sleep(K_SECONDS(1));
	}
	return 0;
}

#endif /* CONFIG_SOC_SERIES_STM32L4X */
