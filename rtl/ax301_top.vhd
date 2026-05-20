-- ax301_top.vhd — NEORV32 SoC wrapper for 黑金 AX301 (EP4CE6F17C8)
--
-- Memory map (NEORV32 fixed):
--   0x00000000 - 0x00007FFF : IMEM  (32 KB, M9K BRAM, instruction memory)
--   0x80000000 - 0x80001FFF : DMEM  (8 KB, M9K BRAM, data memory)
--   0x40000000 - 0x41FFFFFF : SDRAM (32 MB, via XBUS Wishbone → sdram_ctrl)
--   0xFFE00000              : Boot ROM (internal, ~4 KB, NEORV32 bootloader)
--   0xFFF50000              : UART0 (internal, 115200 baud = 50MHz/434)
--   0xFFFC0000              : GPIO  (internal, gpio_o[3:0] → LED)
--
-- Boot sequence (BOOT_MODE_SELECT=0):
--   CPU resets → bootloader ROM → waits on UART for firmware upload
--   Send firmware with: neorv32/sw/image_gen/uart_upload.sh /dev/ttyUSB0 app.bin
--   Bootloader default baud: 19200

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library neorv32;
use neorv32.neorv32_package.all;

entity ax301_top is
  port (
    CLOCK  : in    std_ulogic;                     -- 50 MHz
    KEY2   : in    std_ulogic;                     -- active-low reset button
    -- UART (PL2303 → /dev/ttyUSB0)
    RXD    : in    std_ulogic;
    TXD    : out   std_ulogic;
    -- LEDs (active-HIGH on AX301 — pin HIGH = LED visible ON;
    -- see reference-ax301-board-quirks memory).  Empirically verified
    -- with led_walker bring-up bitstream on 2026-05-17.
    LED    : out   std_ulogic_vector(3 downto 0);
    -- SDRAM (HY57V2562GTR, 32 MB)
    S_CLK  : out   std_ulogic;
    S_CKE  : out   std_ulogic;
    S_NCS  : out   std_ulogic;
    S_NRAS : out   std_ulogic;
    S_NCAS : out   std_ulogic;
    S_NWE  : out   std_ulogic;
    S_BA   : out   std_ulogic_vector(1 downto 0);
    S_A    : out   std_ulogic_vector(12 downto 0);
    S_DQM  : out   std_ulogic_vector(1 downto 0);
    S_DB   : inout std_ulogic_vector(15 downto 0);
    -- SD card (SPI mode)
    SD_CLK : out   std_ulogic;
    SD_DI  : out   std_ulogic;  -- MOSI (controller → card)
    SD_DO  : in    std_ulogic;  -- MISO (card → controller)
    SD_NCS : out   std_ulogic
  );
end entity ax301_top;

architecture rtl of ax301_top is

  -- ── Internal signals ──────────────────────────────────────────────────────
  signal rstn_int    : std_ulogic;
  signal por_cnt     : std_ulogic_vector(3 downto 0) := (others => '0');
  signal gpio_out    : std_ulogic_vector(31 downto 0);

  -- XBUS (Wishbone) signals
  signal xbus_adr    : std_ulogic_vector(31 downto 0);
  signal xbus_dat_o  : std_ulogic_vector(31 downto 0);
  signal xbus_dat_i  : std_ulogic_vector(31 downto 0);
  signal xbus_we     : std_ulogic;
  signal xbus_sel    : std_ulogic_vector(3 downto 0);
  signal xbus_stb    : std_ulogic;
  signal xbus_cyc    : std_ulogic;
  signal xbus_ack    : std_ulogic;
  signal xbus_err    : std_ulogic;

  -- ── Wishbone-to-sdram_ctrl bridge (Verilog component) ────────────────────
  component wb_sdram_ctrl is
    port (
      clk       : in  std_ulogic;
      rst_n     : in  std_ulogic;
      -- XBUS (Wishbone)
      xbus_adr  : in  std_ulogic_vector(31 downto 0);
      xbus_dat_w: in  std_ulogic_vector(31 downto 0);
      xbus_sel  : in  std_ulogic_vector(3 downto 0);
      xbus_we   : in  std_ulogic;
      xbus_stb  : in  std_ulogic;
      xbus_cyc  : in  std_ulogic;
      xbus_dat_r: out std_ulogic_vector(31 downto 0);
      xbus_ack  : out std_ulogic;
      xbus_err  : out std_ulogic;
      -- SDRAM pins
      S_CLK     : out std_ulogic;
      S_CKE     : out std_ulogic;
      S_NCS     : out std_ulogic;
      S_NRAS    : out std_ulogic;
      S_NCAS    : out std_ulogic;
      S_NWE     : out std_ulogic;
      S_BA      : out std_ulogic_vector(1 downto 0);
      S_A       : out std_ulogic_vector(12 downto 0);
      S_DQM     : out std_ulogic_vector(1 downto 0);
      S_DB      : inout std_ulogic_vector(15 downto 0);
      -- Debug
      dbg_leds  : out std_ulogic_vector(3 downto 0)
    );
  end component;

  signal dbg_leds : std_ulogic_vector(3 downto 0);

  -- ── wb_sha256 bridge (RoT measured-boot peripheral, base 0xF1000000) ────
  component wb_sha256 is
    port (
      clk        : in  std_ulogic;
      rst_n      : in  std_ulogic;
      xbus_adr   : in  std_ulogic_vector(31 downto 0);
      xbus_dat_w : in  std_ulogic_vector(31 downto 0);
      xbus_sel   : in  std_ulogic_vector(3 downto 0);
      xbus_we    : in  std_ulogic;
      xbus_stb   : in  std_ulogic;
      xbus_cyc   : in  std_ulogic;
      xbus_dat_r : out std_ulogic_vector(31 downto 0);
      xbus_ack   : out std_ulogic;
      xbus_err   : out std_ulogic
    );
  end component;

  -- ── wb_altasmi_parallel (EPCS controller, base 0xF2000000) ─────────────
  component wb_altasmi_parallel is
    port (
      clk        : in  std_ulogic;
      rst_n      : in  std_ulogic;
      xbus_adr   : in  std_ulogic_vector(31 downto 0);
      xbus_dat_w : in  std_ulogic_vector(31 downto 0);
      xbus_sel   : in  std_ulogic_vector(3 downto 0);
      xbus_we    : in  std_ulogic;
      xbus_stb   : in  std_ulogic;
      xbus_cyc   : in  std_ulogic;
      xbus_dat_r : out std_ulogic_vector(31 downto 0);
      xbus_ack   : out std_ulogic;
      xbus_err   : out std_ulogic
    );
  end component;

  -- ── wb_altremote_update (remote-reconfig, base 0xF3000000) ─────────────
  component wb_altremote_update is
    port (
      clk        : in  std_ulogic;
      rst_n      : in  std_ulogic;
      xbus_adr   : in  std_ulogic_vector(31 downto 0);
      xbus_dat_w : in  std_ulogic_vector(31 downto 0);
      xbus_sel   : in  std_ulogic_vector(3 downto 0);
      xbus_we    : in  std_ulogic;
      xbus_stb   : in  std_ulogic;
      xbus_cyc   : in  std_ulogic;
      xbus_dat_r : out std_ulogic_vector(31 downto 0);
      xbus_ack   : out std_ulogic;
      xbus_err   : out std_ulogic
    );
  end component;

  -- ── wb_tpu_accel (Plan C-1 integrated TPU peripheral, base 0xF0000000) ──
  component wb_tpu_accel is
    port (
      clk        : in  std_ulogic;
      rst_n      : in  std_ulogic;
      xbus_adr   : in  std_ulogic_vector(31 downto 0);
      xbus_dat_w : in  std_ulogic_vector(31 downto 0);
      xbus_sel   : in  std_ulogic_vector(3 downto 0);
      xbus_we    : in  std_ulogic;
      xbus_stb   : in  std_ulogic;
      xbus_cyc   : in  std_ulogic;
      xbus_dat_r : out std_ulogic_vector(31 downto 0);
      xbus_ack   : out std_ulogic;
      xbus_err   : out std_ulogic;
      dbg_leds   : out std_ulogic_vector(3 downto 0)
    );
  end component;

  -- XBUS mux: TPU @0xF00xxxxx, SHA @0xF10xxxxx, ASMI @0xF20xxxxx, REMOTE @0xF30xxxxx, else SDRAM
  signal tpu_range    : std_ulogic;
  signal sha_range    : std_ulogic;
  signal asmi_range   : std_ulogic;
  signal remote_range : std_ulogic;
  signal periph_range : std_ulogic;  -- any of the F0x/F1x/F2x/F3x slaves

  signal tpu_stb    : std_ulogic;
  signal sha_stb    : std_ulogic;
  signal asmi_stb   : std_ulogic;
  signal remote_stb : std_ulogic;
  signal sdram_stb  : std_ulogic;

  signal tpu_dat    : std_ulogic_vector(31 downto 0);
  signal tpu_ack    : std_ulogic;
  signal tpu_err    : std_ulogic;
  signal tpu_dbg    : std_ulogic_vector(3 downto 0);
  signal sha_dat    : std_ulogic_vector(31 downto 0);
  signal sha_ack    : std_ulogic;
  signal sha_err    : std_ulogic;
  signal asmi_dat   : std_ulogic_vector(31 downto 0);
  signal asmi_ack   : std_ulogic;
  signal asmi_err   : std_ulogic;
  signal remote_dat : std_ulogic_vector(31 downto 0);
  signal remote_ack : std_ulogic;
  signal remote_err : std_ulogic;
  signal sdram_dat  : std_ulogic_vector(31 downto 0);
  signal sdram_ack  : std_ulogic;
  signal sdram_err  : std_ulogic;

begin

  -- ── Power-on reset ────────────────────────────────────────────────────────
  -- AX301 has no external pull-up on KEY2 and Cyclone IV E pin E16 doesn't
  -- support internal WEAK_PULL_UP_RESISTOR (Quartus 21.1 fitter rejects it),
  -- so the original "rstn_int <= KEY2 and por_cnt(3)" wedges at 0 whenever
  -- the user isn't actively holding KEY2 — CPU never leaves reset, stage2
  -- silent on UART.  Bring-up 2026-05-17 confirmed empirically.  Drop KEY2
  -- from the reset path; the POR counter alone releases reset 8 cycles
  -- after CLOCK is stable.  Cost: KEY2 no longer functions as a manual
  -- reset (use power-cycle or re-JTAG-load to reset).
  por: process(CLOCK)
  begin
    if rising_edge(CLOCK) then
      if por_cnt(3) = '0' then
        por_cnt <= std_ulogic_vector(unsigned(por_cnt) + 1);
      end if;
    end if;
  end process;
  rstn_int <= por_cnt(3);

  -- ── NEORV32 processor ─────────────────────────────────────────────────────
  neorv32_top_inst: neorv32_top
  generic map (
    -- Clocking
    CLOCK_FREQUENCY  => 50_000_000,
    -- Boot: 2 = IMEM initialized with application image (stage2 baked into
    -- bitstream as immutable CRTM — bootloader ROM removed).
    BOOT_MODE_SELECT => 2,
    -- ISA: RV32IMAC + base counters (Zaamo needed by U-Boot SMP init path)
    RISCV_ISA_C      => true,
    RISCV_ISA_M      => true,
    RISCV_ISA_U      => true,   -- U-mode needed for nommu Linux userspace (ecall from U-mode)
    RISCV_ISA_Zaamo  => true,
    RISCV_ISA_Zalrsc => true,
    RISCV_ISA_Zicntr => true,
    -- Internal memories
    IMEM_EN          => true,
    IMEM_SIZE        => 32*1024,  -- 32K: stage2 + SHA-256 + LutCodec σ⁻¹ table (Phase 7)
    DMEM_EN          => true,
    DMEM_SIZE        => 8*1024,
    -- External bus (Wishbone → SDRAM)
    XBUS_EN          => true,
    XBUS_TIMEOUT     => 4096,
    XBUS_REGSTAGE_EN => false,
    -- Peripherals: only what we need
    IO_GPIO_NUM      => 4,
    IO_CLINT_EN      => true,
    IO_UART0_EN      => true,
    IO_UART0_RX_FIFO => 4,   -- 2^4 = 16-entry FIFO for Linux console
    IO_UART0_TX_FIFO => 4,   -- 2^4 = 16-entry FIFO for Linux console
    -- Everything else off
    IO_SPI_EN        => true,
    IO_SDI_EN        => false,
    IO_TWI_EN        => false,
    IO_TWD_EN        => false,
    IO_PWM_NUM       => 0,
    IO_WDT_EN        => false,
    IO_TRNG_EN       => false,
    IO_CFS_EN        => false,
    IO_NEOLED_EN     => false,
    IO_GPTMR_NUM     => 0,
    IO_ONEWIRE_EN    => false,
    IO_DMA_EN        => false,
    IO_SLINK_EN      => false,
    OCD_EN           => false,
    DUAL_CORE_EN     => false,
    ICACHE_EN        => true,   -- I-cache needed for SDRAM execution (32-bit bus)
    CACHE_BLOCK_SIZE => 64,    -- 16 words per cache line (default)
    CACHE_BURSTS_EN  => false,  -- non-burst: sdram_ctrl does individual word reads
    DCACHE_EN        => true
  )
  port map (
    clk_i        => CLOCK,
    rstn_i       => rstn_int,
    -- XBUS
    xbus_adr_o   => xbus_adr,
    xbus_dat_o   => xbus_dat_o,
    xbus_cti_o   => open,
    xbus_tag_o   => open,
    xbus_dat_i   => xbus_dat_i,
    xbus_we_o    => xbus_we,
    xbus_sel_o   => xbus_sel,
    xbus_stb_o   => xbus_stb,
    xbus_cyc_o   => xbus_cyc,
    xbus_ack_i   => xbus_ack,
    xbus_err_i   => xbus_err,
    -- GPIO
    gpio_o       => gpio_out,
    -- UART0
    uart0_txd_o  => TXD,
    uart0_rxd_i  => RXD,
    -- SPI (SD card)
    spi_clk_o    => SD_CLK,
    spi_dat_o    => SD_DI,
    spi_dat_i    => SD_DO,
    spi_csn_o(0) => SD_NCS,
    spi_csn_o(1) => open,
    spi_csn_o(2) => open,
    spi_csn_o(3) => open,
    spi_csn_o(4) => open,
    spi_csn_o(5) => open,
    spi_csn_o(6) => open,
    spi_csn_o(7) => open
  );

  -- DEBUG MODE: LEDs driven by XBUS debug latches (AX301 LEDs are
  -- active-HIGH; pin HIGH = LED visible ON).  Drive pin directly from
  -- the sticky/live flag so LED ON corresponds to "flag set".
  -- LED0: any XBUS request seen (sticky)
  -- LED1: SDRAM-addressed request seen (sticky)
  -- LED2: SDRAM ACK completed (sticky)
  -- LED3: currently pending (live)
  LED(0) <= dbg_leds(0);
  LED(1) <= dbg_leds(1);
  LED(2) <= dbg_leds(2);
  LED(3) <= dbg_leds(3);

  -- ── Wishbone → SDRAM bridge ───────────────────────────────────────────────
  -- ── XBUS mux (TPU / SHA / ASMI / REMOTE / SDRAM) ──────────────────────
  tpu_range    <= '1' when xbus_adr(31 downto 20) = x"F00" else '0';
  sha_range    <= '1' when xbus_adr(31 downto 20) = x"F10" else '0';
  asmi_range   <= '1' when xbus_adr(31 downto 20) = x"F20" else '0';
  remote_range <= '1' when xbus_adr(31 downto 20) = x"F30" else '0';
  periph_range <= tpu_range or sha_range or asmi_range or remote_range;

  tpu_stb    <= xbus_stb and tpu_range;
  sha_stb    <= xbus_stb and sha_range;
  asmi_stb   <= xbus_stb and asmi_range;
  remote_stb <= xbus_stb and remote_range;
  sdram_stb  <= xbus_stb and (not periph_range);

  xbus_ack   <= tpu_ack or sha_ack or asmi_ack or remote_ack or sdram_ack;
  xbus_err   <= tpu_err or sha_err or asmi_err or remote_err or sdram_err;
  xbus_dat_i <= tpu_dat    when tpu_ack    = '1' else
                sha_dat    when sha_ack    = '1' else
                asmi_dat   when asmi_ack   = '1' else
                remote_dat when remote_ack = '1' else
                sdram_dat;

  wb_tpu_inst: wb_tpu_accel
  port map (
    clk        => CLOCK,
    rst_n      => rstn_int,
    xbus_adr   => xbus_adr,
    xbus_dat_w => xbus_dat_o,
    xbus_sel   => xbus_sel,
    xbus_we    => xbus_we,
    xbus_stb   => tpu_stb,
    xbus_cyc   => xbus_cyc,
    xbus_dat_r => tpu_dat,
    xbus_ack   => tpu_ack,
    xbus_err   => tpu_err,
    dbg_leds   => tpu_dbg
  );

  wb_sha256_inst: wb_sha256
  port map (
    clk        => CLOCK,
    rst_n      => rstn_int,
    xbus_adr   => xbus_adr,
    xbus_dat_w => xbus_dat_o,
    xbus_sel   => xbus_sel,
    xbus_we    => xbus_we,
    xbus_stb   => sha_stb,
    xbus_cyc   => xbus_cyc,
    xbus_dat_r => sha_dat,
    xbus_ack   => sha_ack,
    xbus_err   => sha_err
  );

  wb_altasmi_inst: wb_altasmi_parallel
  port map (
    clk        => CLOCK,
    rst_n      => rstn_int,
    xbus_adr   => xbus_adr,
    xbus_dat_w => xbus_dat_o,
    xbus_sel   => xbus_sel,
    xbus_we    => xbus_we,
    xbus_stb   => asmi_stb,
    xbus_cyc   => xbus_cyc,
    xbus_dat_r => asmi_dat,
    xbus_ack   => asmi_ack,
    xbus_err   => asmi_err
  );

  wb_altremote_inst: wb_altremote_update
  port map (
    clk        => CLOCK,
    rst_n      => rstn_int,
    xbus_adr   => xbus_adr,
    xbus_dat_w => xbus_dat_o,
    xbus_sel   => xbus_sel,
    xbus_we    => xbus_we,
    xbus_stb   => remote_stb,
    xbus_cyc   => xbus_cyc,
    xbus_dat_r => remote_dat,
    xbus_ack   => remote_ack,
    xbus_err   => remote_err
  );

  wb_sdram_inst: wb_sdram_ctrl
  port map (
    clk        => CLOCK,
    rst_n      => rstn_int,
    xbus_adr   => xbus_adr,
    xbus_dat_w => xbus_dat_o,
    xbus_sel   => xbus_sel,
    xbus_we    => xbus_we,
    xbus_stb   => sdram_stb,
    xbus_cyc   => xbus_cyc,
    xbus_dat_r => sdram_dat,
    xbus_ack   => sdram_ack,
    xbus_err   => sdram_err,
    S_CLK      => S_CLK,
    S_CKE      => S_CKE,
    S_NCS      => S_NCS,
    S_NRAS     => S_NRAS,
    S_NCAS     => S_NCAS,
    S_NWE      => S_NWE,
    S_BA       => S_BA,
    S_A        => S_A,
    S_DQM      => S_DQM,
    S_DB       => S_DB,
    dbg_leds   => dbg_leds
  );

end architecture rtl;
