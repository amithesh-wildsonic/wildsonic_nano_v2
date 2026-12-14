/* SPDX-License-Identifier: Apache-2.0 */
/* Minimal console-only checkpoint for the STM32WB55 board/toolchain port. */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int main(void)
{
	printk("WildSonic WB55 bootstrap started\n");
	printk("Zephyr console is responding\n");

	while (true) {
		k_sleep(K_SECONDS(5));
		printk("WB55 console heartbeat\n");
	}

	return 0;
}
