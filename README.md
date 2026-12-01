# linux-sm8250: server enablement for Sony Xperia 5 II (pdx206)

Mainline Linux for Qualcomm SM8250 phones, focused on running a **Sony
Xperia 5 II (pdx206, "edo")** as a headless, always-on Linux server: wired
networking over USB-C, network boot into RAM, container networking with eBPF,
NFS client storage and external power without a battery. Internal UFS storage
is a research track, not a requirement.

Based on the Nura (postmarketOS) SoC kernel
[`soc/qualcomm-sm8250/linux`](https://gitlab.nura.eco/soc/qualcomm-sm8250/linux).
The goal is to send everything back to Nura and upstream.

## Branches

| Branch | Content |
|---|---|
| `pdx206/7.3` (default) | our work, rebased on Nura `7.3.0-dev` |
| `nura/7.3.0-dev` | unmodified mirror of the Nura branch |
| `master` | torvalds/linux (fork parent) |

## Roadmap

| Area | Status | Notes |
|---|---|---|
| Boot on pdx206 (Nura 7.2 kernel) | ✅ | Boot image header v0 + appended DTB; dtbo = 2 zero bytes (XBoot bug) |
| USB gadget (NCM + ACM) | ✅ | |
| Kernel config fragment: eBPF container networking | ⬜ | `NET_CLS_BPF`, `IP_SET*`, `NETFILTER_XT_SET`, `GENEVE`, `XT_TARGET_{TPROXY,MARK,CT}`, `XT_MATCH_SOCKET`, `NET_SCH_FQ`, `SCHEDSTATS`, `XFRM_USER`, `INET_ESP`, ... |
| Kernel config fragment: storage | ⬜ | NFSv4.2 client (already modules: `NFS_FS`, `NFS_V4`, `NFS_V4_2`, `SUNRPC`), device-mapper, XFS, squashfs + overlayfs for a RAM-resident root |
| USB host + Type-C/PD on edo (PM8150B TCPM, dwc3 role switch) | ⬜ | DT: `pm8150b_typec`, `pm8150b_vbus`, connector graph to HS/SS PHYs |
| USB 3 Gigabit Ethernet (RTL8153) in initramfs, network boot | ⬜ | `USB_RTL8152=y` |
| Reboot to bootloader from Linux | ⬜ | `qcom-pon` + `reboot-mode` built in |
| Batteryless operation | ⬜ | charger / fuel gauge behaviour with a battery eliminator |
| UFS (optional) | ⬜ research | Upstream disables UFS on edo: a UFS command erases the chip including the bootloader. Needs the faulty command identified and quirked before enabling. **Do not enable UFS on this device without that fix.** |

## Building

```sh
make ARCH=arm64 LLVM=1 defconfig <fragments>   # fragments: TBD
make ARCH=arm64 LLVM=1 -j"$(nproc)" Image.gz dtbs modules
```

Device tree: `arch/arm64/boot/dts/qcom/sm8250-sony-xperia-edo-pdx206.dts`.

## License

GPL-2.0, see `COPYING`.
