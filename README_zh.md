# NEORV32 硬件信任根 PoC

> 本仓库是
> [`see_neorv32_run_linux`](https://github.com/14sea/see_neorv32_run_linux)
> 的 **硬件信任根 fork** —— 后者是第一个在 NEORV32 软核上跑起 nommu Linux
> 的姊妹项目。本 repo 复用同一套 Linux 启动栈，在上面叠加了 SHA-256
> Wishbone 外设、measured-boot stage2，以及烧进比特流的金条 hash（Phase A
> CRTM）。编译流程与已知坑见 [`CLAUDE.md`](CLAUDE.md)；本文件是威胁模型。

English: [`README.md`](README.md)

---

## 威胁模型 — 范围

本仓库在 NEORV32 Linux SD 启动路径之上叠加的 measured-boot 信任根
（`sw/stage2_loader/`、`rtl/wb_sha256.v`、`host/sd_*.py`）。

目标是建立一条 **不可变、物理锚定** 的 CRTM（Core Root of Trust for
Measurement），契合「工业安全网关 / 冷钱包」这类姿态：任何对启动载荷
的改动都必须是 **昂贵且物理可观测的**（JTAG 重烧一份新比特流）。

## 信任链（Phase A，当前状态）

```
  FPGA 比特流 (.rbf on SPI flash, 受 JTAG 物理保护)
        │       内含:
        │         - NEORV32 核 + wb_sha256 外设
        │         - stage2 loader .text      (IMEM_INIT_FILE)
        │         - rot_golden_{image,dtb,initrd}[8]  (stage2 .rodata)
        ▼
  BOOT_MODE_SELECT=2  →  CPU 直接从 IMEM 执行 stage2
        │
        ▼
  stage2 读 SD blob → 对 SDRAM 里每段载荷跑 wb_sha256
        │
        ├── 与 rot_golden_* 比对 (烧进比特流)
        │       不匹配 → 停机 (while(1){})
        │       匹配   → 继续
        ▼
  打 DTB 的 initrd sentinel → 跳到 kernel @ 0x40000000
```

信任锚是比特流本身。`rot_golden.h` 由 `host/gen_golden.py` 在每次 stage2
编译前从当前 `output/{Image,neorv32_ax301.dtb,neo_initramfs.cpio.gz}`
重新生成，所以要产生一份合法的新构建 **必须**：

1. 重编 stage2
2. 重跑 Quartus（本项目约 10 分钟）
3. JTAG 重烧 SPI flash 里的比特流

运行时没有任何路径可以更新金条 —— 没有 MMIO 寄存器，没有可写内存，没
有 OTA 更新。被攻陷的用户空间也碰不到它们。

## 已防御的攻击面

| # | 攻击                                        | 关闭阶段        | 如何拦截 |
|---|---------------------------------------------|-----------------|----------|
| 1 | 翻 SD 卡上载荷的 bit                        | Phase 3/4       | stage2 测得的 hash ≠ 金条 → 停机 |
| 2 | 整张 SD 换成自洽的 blob                     | **Phase A（本轮）** | 金条在比特流里，不在 SD 上 |
| 3 | 通过 UART 注入一份替换的 stage2             | Phase 5         | `BOOT_MODE_SELECT=2`；没有 bootloader ROM 路径 |
| 4 | dispatcher fall-through 到 xmodem U-Boot 上传 | Phase 5       | 默认 case 改成告警，不再是 `mode_uboot()` |
| 5 | 竞争：先打 DTB sentinel 再重新 hash         | Phase 3         | 测量步骤跑在 sentinel 打补丁 **之前** |

### 硬件实测通过

- **干净启动** — `boot_sd.py --locked` → 三条 `[OK]` → shell。
- **翻 DTB 一个 byte + `sd_update.py --dtb`（header hash 按篡改后的 DTB
  重算，恰好是 Phase 4 无法识破的场景）** → stage2 打印
  `DTB ... [MISMATCH] golden=0xf6774d5d…` 并停在 `while(1){}`。之后从
  `/tmp/dtb.clean` 还原 SD 卡，再跑一次 clean boot 验证恢复。

## 残留风险（Phase A 明确不处理）

1. **JTAG 物理接触。** 任何能把 USB-Blaster 接上 10-pin 排针的人都可以
   用一份任意比特流覆写 SPI flash（包括那些 `rot_golden_*` 已经匹配恶意
   载荷的版本）。这是经典的「恶女仆拿起螺丝刀」威胁。缓解手段属于未来
   阶段：`nCONFIG` 跳线熔断 / 物理 JTAG 禁用 / tamper-evident 外壳。
   EP4CE6 没有可一次性编程的熔丝可以永久关掉 JTAG，所以这里所有的缓解
   手段都是机械性的。

2. **绕过 JTAG 的 SPI flash 重烧。** Cyclone IV 的 EPCS/EPCQ flash 也可
   以通过板载 SPI 排针直接写。与 #1 同类（需要物理接触，无运行时暴露）。

3. **构建工具链的供应链攻击** —— 包括 Quartus、xPack GCC、`neorv32/`
   子模块里的 RTL 源。目前没有可复现构建的故事，PoC 信任构建主机。

4. **Glitching / 侧信道。** SHA-256 核是最平凡的迭代实现，没有掩码保护。
   电压 / 时钟毛刺攻击 `any_bad ? halt : continue` 这条比较分支，可以
   跳过检查。不在防御范围。

5. **SDRAM DMA 污染窗口。** `wb_sha256` 算完最后一段载荷和 `jalr` 到
   kernel 之间，数据仍然躺在 SDRAM 里。这个 SoC 除了 CPU 本身没有其他
   DMA master，所以这个窗口没意思 —— 但将来任何新加的 DMA 外设都会把
   它打开。当作一条 RTL review 的不变量来维护。

6. **没有回滚保护。** `rot_golden_*` 没有版本号，所以有 JTAG 的攻击者
   可以刷回一份 **更旧的合法** 比特流（例如一份已知存在可利用内核漏洞
   的版本）。同 #1 一类；未来可以在 SPI flash 的 OTP 区里放一个单调计
   数器，但 EP4CE6 没有这个原语。

7. **启动后 initramfs / 用户空间被攻陷。** 内核一旦运行起来，RoT 的使
   命就已完成。运行时完整性（dm-verity、IMA 等）不在本 PoC 范围内。

## Phase B —— 未来：签名启动

Phase A 把金条固化在硅片里，强度很高但也很脆：每更新一次内核就要重跑
一次 Quartus。Phase B 会把 `rot_golden_*` 换成 stage2 `.rodata` 里的
**Ed25519 公钥**，加上 SD header 上的一段签名。stage2 会用公钥验证对
三段 payload hash 的签名，这样合法更新只要写一次 SD 就够（不用再重烧
比特流）。权衡：

- 优点：解耦发布节奏与 FPGA 重烧
- 优点：可以通过 tamper-evident 的钥匙仪式做现场更新
- 缺点：Ed25519 要吃掉 ~3-4k LE（相比之下金条常量占 0 LE —— 它们坐在
  IMEM .rodata 里）
- 缺点：引入了目前不存在的「私钥托管」问题

Phase B 暂不排期。对本仓库瞄准的冷部署场景（气隙网关、硬件钱包参考设
计）来说，Phase A 已经够用。

## RoT 路径任何改动后要重跑的测试

```bash
# 1. 干净启动必须仍然成功
python3 host/boot_sd.py --locked --baud 115200
# 期望: IMAGE/DTB/INITRD 三条 [OK], 进 shell

# 2. 翻 byte 攻击必须仍然停机
cp output/neorv32_ax301.dtb /tmp/dtb.clean
python3 -c "d=bytearray(open('output/neorv32_ax301.dtb','rb').read()); \
            d[100]^=0xFF; open('output/neorv32_ax301.dtb','wb').write(d)"
python3 host/sd_update.py --locked --dtb --no-initrd --baud 115200
python3 host/boot_sd.py --locked --baud 115200 --no-check
# 期望: DTB [MISMATCH] golden=0xf6774d5d... 然后 hang

# 3. 还原
cp /tmp/dtb.clean output/neorv32_ax301.dtb
python3 host/sd_update.py --locked --dtb --no-initrd --baud 115200
```

对 `host/gen_golden.py`、`sw/stage2_loader/main.c` 的 hash 比较、或
`host/sd_layout.sha256_for_card()` 的任何改动都必须通过上面三步。
