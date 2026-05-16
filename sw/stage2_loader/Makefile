# stage2_loader/Makefile — xmodem receiver that loads U-Boot to SDRAM

MARCH = rv32imc_zicsr_zifencei

# xPack RISC-V bare-metal toolchain. Override on the command line or via
# environment if `riscv-none-elf-gcc` is not already on $PATH:
#   make RISCV_PREFIX=/path/to/bin/riscv-none-elf-
RISCV_PREFIX ?= riscv-none-elf-

EFFORT = -Os

# 32 KB IMEM (bumped 16K→32K for Phase 7: stage2 + SHA-256 driver +
# LutCodec C port (σ⁻¹ table for pin-friendly columns).  Must match
# IMEM_SIZE in rtl/ax301_top.vhd or boot will fault.
USER_FLAGS += -Wl,--defsym,__neorv32_rom_size=32k
USER_FLAGS += -Wl,--defsym,__neorv32_ram_size=8k

NEORV32_HOME ?= ../../neorv32

# Regenerate rot_golden.h from the current output/ payloads before each
# build. Phase-A CRTM: the three expected SHA-256 digests live in stage2
# .rodata, which rides into the FPGA bitstream via IMEM_INIT_FILE. Any
# change to Image/DTB/initrd therefore forces stage2 rebuild + Quartus
# recompile + JTAG reflash (intended cost of a bitstream-rooted trust).
.PHONY: rot_golden
rot_golden:
	@python3 ../../host/gen_golden.py

# Phase 7: σ⁻¹ table for the on-chip LutCodec C port.  Sourced from
# $EP4CE6_REPO/results/sigma_inv_fb8_groups.json (default
# /home/test/EP4CE6).  Output sw/stage2_loader/lutcodec_data.h is
# gitignored — regenerated on every build.
.PHONY: lutcodec_data
lutcodec_data:
	@python3 ../../host/gen_lutcodec_data.py

main.c: rot_golden lutcodec_data
lutcodec.c: lutcodec_data

include $(NEORV32_HOME)/sw/common/common.mk
