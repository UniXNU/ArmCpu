# ArmCpu

ARM64 GICv3 interrupt controller, generic timer, IPI, and PSCI idle/deep-sleep driver for UniXNU.

- Supports exclusive (`armcpu_spi_attach`) and shared (`armcpu_spi_share`) SPI routing, including the extended SPIs of a GICv3.1 distributor (INTID 4096 to 5119), GIC SGI or software-pended SPI IPIs (`armcpu-spi-ipi=1`), and PSCI `CPU_SUSPEND` idle parking with debugger xcall wakeup.
- Runs on Snapdragon SoCs (including SM8550 / `sheng`) and QEMU `virt`.

Build and interface details: [documentation](https://unixnu.com/drivers/arm-cpu). Component sources and dependencies: [catalog](https://unixnu.com/reference/components).
