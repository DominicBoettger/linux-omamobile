# FreeSilicon Linux Kernel (`linux-omamobile`)

Clean-room downstream fork of [Omamobile](https://omamobile.org)'s mainline Linux (`v7.3`) kernel, adding bring-up, PowerVR Volcanic GPU support, memory-fabric DVFS, and zero-copy inter-IP synchronization for **Google Pixel 10 (`laguna`: `mustang` Pro XL & `rango` Pro Fold)**, staged **Google Pixel 11 (`malibu`, Tensor G6)** topology, and upstream Tensor Pixel devices.

Upstream Linux kernel documentation remains untouched in [`README`](README) so rebases stay clean.

---

## Key FreeSilicon Additions

| Subsystem | Branch / PR | Summary |
| --- | --- | --- |
| **Laguna 3-Bus Memory-Fabric OPP & Dynamic CDM Stride** | [`laguna/cpufreq-dvfs` (`#3`)](https://github.com/freesilicon/linux-omamobile/pull/3) | `google-lga-mem-fabric` voting across `GMC + MEMSS + FABHBW` devfreq rails + `cdm_tasks_stride=0` default (**`3.66x`** Vulkan LLM decode lift at the `3148/800/711` knee, clean idle drop to `198/409/178/172 MHz`, `checkpatch --strict 0/0`, `W=1 -Werror 0/0`). |
| **Event-Driven `iif` DMA-Fence Bridge** | [`omamobile` (`#2`)](https://github.com/freesilicon/linux-omamobile/pull/2) | `soc/google/iif` clean-room DMA-fence bridge enabling zero-copy GPU <-> TPU synchronization across unified RAM. |
| **Laguna GPU PFSM DVFS & Thermal Cooling** | [`laguna/cpufreq-dvfs` (`#1`)](https://github.com/freesilicon/linux-omamobile/pull/1) | PowerVR Volcanic `DXT-48-1536` PFSM clock provider, `devfreq` governor, and thermal cooling hooks. |
| **Malibu Topology, Retail GXP Guard & Path C** | `feat/malibu-dt-gxp-mcu-pathc` | Clean-room `mbu.dtsi` Laguna -> Malibu delta (128 KiB SMMUv3 windows + MMU-700 PMCG, `santafe` 5 host SIDs + 3 guest mailboxes, 2-core `gxp-mbu` at `1190.4 MHz`, 3-region GPU, GSA SID `0x8701`), fail-closed retail `work_mode=direct` guard, and the `malibu_path_c.config` RAM-boot fragment. See [Malibu (Pixel 11)](#malibu-pixel-11-tensor-g6). |
| **Laguna Device Bring-Up** | `laguna/phase3-ufs-wifi-battery`, `laguna/phase4-pvr-volcanic`, `laguna/phase5-aoc-audio-bt` | Pixel 10 (`mustang` / `rango` dual-panel Fold `DSI-1` + `DSI-2`) display, touch, UFS, PCIe/Wi-Fi, PowerVR Volcanic DRM (`pvr_laguna`), and AoC audio/BT enablement. |

---

## Malibu (Pixel 11, Tensor G6)

### Laguna -> Malibu delta (`arch/arm64/boot/dts/exynos/google/mbu.dtsi`)

`mbu.dtsi` is a Stage 2 topology file. Its reserved-memory carveouts are live. Its device nodes are disabled stubs until the interrupt, clock, coherency and power-domain wiring is captured. No board `.dts` includes it yet.

| Block | Laguna | Malibu |
| --- | --- | --- |
| SMMUv3 window | `0x40000` (256 KiB) | `0x20000` (128 KiB), plus MMU-700 TCU PMCG nodes (`arm,smmu-v3-pmcg`) on `amb`, `disp` and `med` |
| SMMU bases | `tpu 0x36200000`, `aur 0x385c0000`, `amb 0x5b80000`, `dpu 0xed80000`, `ispfe 0xfd00000`, `inf 0x35100000` | `tpu 0x36100000`, `aurdsp 0x385be000`, `amb 0x4190000`, `disp 0xf190000`, `med 0x3d190000`, `inf` removed (`gpu 0x34c00000` unchanged) |
| EdgeTPU | `buenos`: 2 regions, 10 host SIDs, 20 MiB `tpu_fw` | `santafe`: 5 regions, host SIDs `0x00/0x10/0x40/0x80/0x90`, 3 guest mailboxes (`0x36514000/8000/c000`), 10 MiB host + 3 x 2 MiB guest firmware |
| Preserved | `gcip-dma-window 0x84000000 + 0xf7bf00000`, IIF tables `0xa1360000`/`0xa1380000`, GXP carveouts, `gpu_fw@b9f00000` | unchanged |
| Aurora DSP | `gxp-lga`, 3 cores, top OPP 1065.6 MHz | `gxp-mbu`, 2 cores (`core0`, `core1`), top OPP 1190.4 MHz, `aurdsp_smmu` SID `0x0` |
| GPU / GSA | 8 GPU regions, GSA SID `0x8201` | 3 regions (`rgx`, `mba_glue`, `mba_client`), GSA SID `0x8701`, `gsa-gme` `0x7b8000` |

### Retail `work_mode=mcu` vs `direct`

- Retail Malibu runs Aurora in `work_mode=mcu`, which is the `gxp_scratchpad` default. GSA authenticates the MCU firmware from a `0x5000`-byte v2 `_pq` header over the GSA MBA mailbox.
- TZPC keeps the Aurora Core 0 CSR block (`PA 0x38a04004`) secure-only on retail firmware. A non-secure AP access raises an immediate access-control warm reset, so the AP must never touch it on retail firmware.
- For `google,gxp-mbu` devices, `gxp_scratchpad_init()` refuses `work_mode=direct` with `-EPERM` and logs the reason. It only allows direct mode after an explicit opt-in: the `allow_retail_direct_mode=1` module parameter or the `google,allow-retail-direct-mode` DT property (`drivers/soc/google/gxp/dts/gxp-retail-direct-optin.dtso`). Only opt in on firmware that programs the TZPC non-secure, and only with `gxp-direct-scratchpad.dtso` merged into the boot-time DTB.
- Non-retail compatibles (`google,gxp-aurora`) keep their existing direct-mode behaviour.

### Path C RAM boot (NS-EL1 `arm-smmu-v3`, no pKVM)

Path C runs the mainline `arm-smmu-v3` driver and the SMMUv3 PMCG PMU from non-secure EL1, with no pKVM hypervisor taking the SMMUs over for host Stage-2. It does not touch `PA 0x38a04004`.

1. Build: `make ARCH=arm64 defconfig malibu_path_c.config && make ARCH=arm64 Image.gz`. The fragment sets `ARM_SMMU_V3=y`, `ARM_SMMU_V3_PMU=y`, `GOOGLE_GXP_SCRATCHPAD=y` and `# CONFIG_KVM is not set`.
2. Package the kernel into a boot image using the same header version as the device's stock boot image. Append `id_aa64mmfr1.vh=0` to the command line so the kernel stays at EL1 under the EL2 hyp stub. For measurement runs, also append `arm64.nomte`.
3. RAM-boot it on an owned, bootloader-unlocked device with `fastboot boot <image>`. Never `fastboot flash`; a reboot returns to the stock slot.
4. Check the result:
   - `dmesg | grep -i smmu` shows the arm-smmu-v3 probe.
   - `ls /sys/bus/event_source/devices/ | grep smmuv3_pmcg` lists the PMCG PMUs.
   - `cat /sys/module/gxp_scratchpad/parameters/work_mode` reports `mcu`.

---

## Related FreeSilicon Stack

- **[freesilicon/mesa](https://github.com/freesilicon/mesa)** — Clean-room Mesa PowerVR Volcanic (`DXT-48-1536`) Vulkan compute (`15.12 t/s` zero-env `llama.cpp`, beating stock Android `14.89 t/s`) & Zink/Hyprland bring-up.
- **[freesilicon/freepvr](https://github.com/freesilicon/freepvr)** — Clean-room Volcanic `FreeUSC` ISA & `FreeCS` command-stream specs and offline validators.
- **[freesilicon/freetpu](https://github.com/freesilicon/freetpu)** — Clean-room bare-metal EdgeTPU (`/dev/edgetpu-soc`) & Cloud TPU C11/C++17 runtime (`zero` vendor `.so`).
- **[freesilicon/freesched](https://github.com/freesilicon/freesched)** — Cross-vendor zero-copy `DMA-BUF`/`AHardwareBuffer` runtime & `ggml` scheduler (Google Tensor + Qualcomm Snapdragon).
- **[freesilicon/omamobile](https://github.com/freesilicon/omamobile)** — Arch Linux ARM + Hyprland + Omarchy device packaging for Pixel 10 (`mustang`/`rango`).

---

## License

Linux kernel GPL-2.0-only (see [`COPYING`](COPYING)).
