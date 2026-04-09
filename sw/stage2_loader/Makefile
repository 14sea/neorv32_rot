# stage2_loader/Makefile — xmodem receiver that loads U-Boot to SDRAM

MARCH = rv32imc_zicsr_zifencei

# xPack RISC-V bare-metal toolchain. Override on the command line or via
# environment if `riscv-none-elf-gcc` is not already on $PATH:
#   make RISCV_PREFIX=/path/to/bin/riscv-none-elf-
RISCV_PREFIX ?= riscv-none-elf-

EFFORT = -Os

# 16 KB IMEM (bumped from 8K to fit SHA-256 RoT measured-boot driver)
USER_FLAGS += -Wl,--defsym,__neorv32_rom_size=16k
USER_FLAGS += -Wl,--defsym,__neorv32_ram_size=8k

NEORV32_HOME ?= ../../neorv32

include $(NEORV32_HOME)/sw/common/common.mk
