#Requires -Version 5.1
<#
.SYNOPSIS
    Read-only hardware & bootloader probe for a rooted PICO 4 Enterprise / PICO 4 Pro
    connected over USB ADB. Makes ZERO modifications to the headset.

.DESCRIPTION
    Collects exact model, DDR type (DDR4 vs DDR5), PICO OS build, bootloader lock state,
    display panel, OV680 sensor module hash, and live AW210XX IR LED driver parameters
    from your headset so you can verify 100% compatibility before flashing anything.
#>
param(
    [string]$OutFile = "probe_report.txt"
)

$ErrorActionPreference = "Continue"
$adb = Get-Command adb -ErrorAction SilentlyContinue
if (-not $adb) {
    Write-Error "adb not found on PATH. Install Android Platform Tools first."
    exit 1
}

Write-Host "Checking connected ADB devices..." -ForegroundColor Cyan
$devs = & adb devices
Write-Host ($devs -join "`n")
if (-not ($devs -match "\tdevice$")) {
    Write-Error "No authorized ADB device found. Enable USB Debugging on your PICO 4 Enterprise and authorize this PC."
    exit 1
}

$report = New-Object System.Collections.Generic.List[string]
function Add-Section([string]$title, [string]$cmd) {
    $report.Add("================================================================")
    $report.Add("## $title")
    $report.Add("================================================================")
    $out = & adb shell $cmd 2>&1
    foreach ($line in $out) { $report.Add([string]$line) }
    $report.Add("")
}

Add-Section "1. Model, DDR Type, Firmware, and Bootloader Lock State" @"
for p in \
  pxr.vendorhw.product.model \
  pxr.vendorhw.product.name \
  ro.vendor.ddr_type \
  ro.pxr.eyetracking.support \
  ro.build.fingerprint \
  ro.pvr.internal.version \
  ro.oem.state \
  ro.boot.flash.locked \
  ro.boot.verifiedbootstate \
  ro.boot.vbmeta.device_state; do
  echo "`$p = `$(getprop `$p)"
done
cat /sys/hwinfo/lpddr_device_type 2>/dev/null || true
cat /sys/hwinfo/version_id 2>/dev/null || true
"@

Add-Section "2. Display Panel (must be sharp_ls026b3sa for current phoenix kernel)" @"
tr ' ' '\n' < /proc/cmdline | grep -iE 'panel|dsi|ddr|verifiedboot|flash' || true
dumpsys SurfaceFlinger --display-id 2>/dev/null | head -n 10 || true
"@

Add-Section "3. Root Access & OV680 Camera Module Verification" @"
su -c 'id; sha256sum /vendor/lib64/camera/com.qti.sensormodule.*ov680* 2>/dev/null || ls -la /vendor/lib64/camera/*ov*'
"@

Add-Section "4. Live AW210XX IR LED Driver State (Read-Only)" @"
su -c 'ls -la /sys/class/leds/ /sys/bus/i2c/devices/*0020* 2>/dev/null; \
for f in brightness max_brightness reg imax; do \
  if [ -r /sys/class/leds/aw210xx_led/`$f ]; then \
    echo "--- `$f ---"; cat /sys/class/leds/aw210xx_led/`$f; \
  fi; \
done'
"@

Add-Section "5. Live Device Tree Camera & AW210XX Check" @"
su -c '
for p in /sys/firmware/devicetree/base/soc/*cci*/*cam-sensor5* /sys/firmware/devicetree/base/soc/i2c@88c000/aw210xx_led@20; do
  if [ -d "`$p" ]; then
    echo "FOUND DT NODE: `$p"
    ls "`$p"
  fi
done
'
"@

Add-Section "6. Partition Layout Summary (by-name, no data read)" @"
su -c 'ls -l /dev/block/by-name | grep -E "boot|dtbo|abl|xbl|vbmeta|recovery|super|persist|picocfg"'
"@

$report | Set-Content -Path $OutFile -Encoding UTF8
Write-Host "`nRead-only probe complete! Saved to: $OutFile" -ForegroundColor Green

# Print key compatibility summary
$txt = Get-Content $OutFile -Raw
Write-Host "`n--- Quick Compatibility Summary ---" -ForegroundColor Yellow
foreach ($pat in @("pxr.vendorhw.product.model.*", "ro.vendor.ddr_type.*", "ro.boot.flash.locked.*", "ro.build.fingerprint.*", ".*ov680.*", ".*sharp_ls026b3sa.*|.*innolux.*")) {
    $m = [regex]::Match($txt, $pat)
    if ($m.Success) { Write-Host "  $($m.Value.Trim())" }
}
