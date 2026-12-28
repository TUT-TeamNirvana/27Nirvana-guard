---
name: flash-boards
description: >-
  Build and flash upper (gimbal) or lower (chassis) STM32 boards via CMSIS-DAP
  with hard UID checks. Use when the user asks to 烧录, flash gimbal/chassis,
  上板, 下板, Vision gimbal, or DAP serial/UID for this dual-board robot.
---

# Flash upper / lower boards

Repo root: `mpc-world-yaw-control`. Toolchain OpenOCD under `D:/Codex/toolchains/stm32`.

## Board map (do not swap)

| Role | Meaning | Known MCU UID | CMake preset | Role define |
|------|---------|---------------|--------------|-------------|
| **下板 / 底盘** | chassis, 4 omni wheels + supercap + referee | `00460028-4d31500a-20323235` | `Debug` | `CHASSIS` |
| **上板 / 云台（当前实车）** | gimbal, small yaw + big yaw DM4310 + pitch EL05 + vision + shooter | `0046004e-374e5007-20363355` *(历史旧板：`00230025-34394706-33353131`)* | `Gimbal-Vision-Debug` (default) or `Gimbal-Debug` | `GIMBAL` |

- 常用 Horco 无线 DAP 序列号：`134244635068`（经常在上下板间切换）或 `7afc8f2e`；**切勿仅凭 DAP 序列号判断上下板，必须以实测 `MCU_UID` 为准**。
- `openocd_dap.cfg` defaults to chassis serial only — never use it blindly for 上板.
- Shared headers / coupled parameters (e.g. `dual_yaw_can.h`、速度/小陀螺上限与功率护栏) → flash **both** boards.

## Preferred method (direct OpenOCD)

`tools/debug_chain.ps1 -Action FlashChassis` does a full-chip backup dump that often fails on wireless DAP.  
Use direct OpenOCD with UID hard-check instead (PowerShell, from repo root). If wireless DAP drops frames at `1000 kHz`, drop `adapter speed` to `500` kHz.

### Shared vars

```powershell
$pwsh = "C:\Program Files\PowerShell\7\pwsh.exe"
$root = (Resolve-Path .).Path
$tc = "D:/Codex/toolchains/stm32"
$ocd = "$tc/openocd/xpack-openocd-0.12.0-7/bin/openocd.exe"
$scripts = "$tc/openocd/xpack-openocd-0.12.0-7/openocd/scripts"
```

### Flash 下板 only (chassis)

```powershell
& $pwsh -NoProfile -ExecutionPolicy Bypass -File ".\tools\debug_chain.ps1" -Action Build -Preset Debug
$elfUnix = ("$root\build\Debug\StandardRobotpp_master.elf").Replace('\','/')
$cfg = "$root\build\flash-chassis.cfg"
@"
source [find interface/cmsis-dap.cfg]
cmsis-dap backend usb_bulk
transport select swd
adapter serial 134244635068
source [find target/stm32f4x.cfg]
adapter speed 500
init
reset halt
set words [read_memory 0x1fff7a10 32 3]
set uid [format "%08x-%08x-%08x" [lindex `$words 0] [lindex `$words 1] [lindex `$words 2]]
echo "MCU_UID=`$uid"
if {![string equal -nocase `$uid {00460028-4d31500a-20323235}]} {error "MCU UID mismatch: expected chassis"}
flash erase_sector 0 0 last
program {$elfUnix} verify reset
shutdown
"@ | Set-Content -Encoding ascii $cfg
& $ocd -s $scripts -f $cfg
```

### Flash 上板 only (gimbal Vision)

```powershell
& $pwsh -NoProfile -ExecutionPolicy Bypass -File ".\tools\debug_chain.ps1" -Action Build -Preset Gimbal-Vision-Debug
$elfUnix = ("$root\build\Gimbal-Vision-Debug\StandardRobotpp_master.elf").Replace('\','/')
$cfg = "$root\build\flash-gimbal.cfg"
@"
source [find interface/cmsis-dap.cfg]
cmsis-dap backend usb_bulk
transport select swd
adapter serial 134244635068
source [find target/stm32f4x.cfg]
adapter speed 500
init
reset halt
set words [read_memory 0x1fff7a10 32 3]
set uid [format "%08x-%08x-%08x" [lindex `$words 0] [lindex `$words 1] [lindex `$words 2]]
echo "MCU_UID=`$uid"
if {![string equal -nocase `$uid {0046004e-374e5007-20363355}]} {error "MCU UID mismatch: expected gimbal"}
flash erase_sector 0 0 last
program {$elfUnix} verify reset
shutdown
"@ | Set-Content -Encoding ascii $cfg
& $ocd -s $scripts -f $cfg
```

For non-vision 上板, use preset `Gimbal-Debug` and ELF under `build\Gimbal-Debug\`.

## Agent rules

1. 烧录前必须向用户明确：目标板（上板 / 下板 / 双板）、以及当前烧录的是**正式主干固件**还是**测试固件**。
2. 必须先获得用户明确“烧录”指令后才执行写入；若当前有 `RM-RTT-Studio.exe` 或后台 `openocd` 占用探针，先释放再烧录。
3. 严禁跳过 UID 硬校验；若读出未知 UID，必须暂停并向用户确认后再更新校验值。
4. 无线 DAP 报 `CMSIS-DAP command CMD_INFO failed` 时，通常为发射端掉电/无线失联或接收端 USB 卡死（需拔插接收器），不要反复盲试覆盖写；偶发传输抖动时优先降频到 `500 kHz` 并重试 `reset halt` + `flash erase_sector 0 0 last`。
5. 烧录完成后汇报：板卡角色、DAP 序列号、MCU UID、CMake Preset、SHA256 与 `Verified OK` 结果。

## RTT note

RTT attach must use the **same DAP serial** as the board under test. Chassis RTT ≠ gimbal RTT.
