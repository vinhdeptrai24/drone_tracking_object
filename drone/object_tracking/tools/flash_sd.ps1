<#
    flash_sd.ps1 - Windows helper for flash_sd.bat.

    This file is not meant to be run by hand. flash_sd.bat handles argument
    parsing, image download/verification, the safety confirmation and the
    payload archive; this script only wraps the parts Windows has no batch
    words for:

        list       show removable USB/SD disks (Number, size, model)
        describe   validate one disk and print its model/size
        write      clean a disk and write a raw .img onto it
        provision  mount the FAT32 boot partition and drop in first-boot config
        eject      flush and eject the card

    It refuses system/boot disks, non-USB/SD buses, and anything outside
    4-64 GiB, mirroring tools/flash_sd.sh.
#>
[CmdletBinding()]
param(
    [Parameter(Position = 0, Mandatory = $true)]
    [ValidateSet('list', 'describe', 'write', 'provision', 'eject')]
    [string]$Action,

    [int]$Disk = -1,
    [string]$Image,
    [string]$User = 'pi',
    [string]$HostName = 'dronepi',
    [string]$Password = '',
    [string]$LaptopIp = '<LAPTOP_IP>',
    [string]$Payload,
    [string]$Drive
)

$ErrorActionPreference = 'Stop'

# Password comes through the environment so batch quoting can never mangle it.
if (-not $Password) {
    if ($env:FLASH_SD_PASSWORD) { $Password = $env:FLASH_SD_PASSWORD }
    else { $Password = 'raspberry' }
}

# -- helpers ------------------------------------------------------------------

function Write-Text {
    # UTF-8 without BOM, LF endings. Bash scripts must not see CRLF or a BOM.
    param([string]$Path, [string]$Text)
    $Text = $Text.Replace("`r`n", "`n")
    $enc = New-Object System.Text.UTF8Encoding($false)
    [IO.File]::WriteAllText($Path, $Text, $enc)
}

function Invoke-Rescan {
    $f = Join-Path $env:TEMP ("flash_sd_rescan_{0}.txt" -f $PID)
    Set-Content -LiteralPath $f -Value 'rescan' -Encoding ASCII
    & diskpart /s $f | Out-Null
    Remove-Item -LiteralPath $f -Force -ErrorAction SilentlyContinue
}

function Assert-SafeDisk {
    param([int]$Number)
    $d = Get-Disk -Number $Number -ErrorAction Stop
    if ($d.IsSystem) { throw "disk $Number is the system disk" }
    if ($d.IsBoot)   { throw "disk $Number is the boot disk" }
    if ($d.BusType -notin @('USB', 'SD', 'MMC')) {
        throw "disk $Number is '$($d.BusType)'; expected a USB SD-card reader (refusing internal storage)"
    }
    if ($d.Size -lt 4GB -or $d.Size -gt 64GB) {
        $gb = [math]::Round($d.Size / 1GB, 1)
        throw "disk $Number is $gb GiB; expected a 4-64 GiB SD card"
    }
    return $d
}

function Get-BootPartition {
    param([int]$Number)
    $p = $null
    for ($i = 0; $i -lt 40; $i++) {
        $p = Get-Partition -DiskNumber $Number -PartitionNumber 1 -ErrorAction SilentlyContinue
        if ($p) { break }
        Start-Sleep -Milliseconds 500
    }
    if (-not $p) { throw "partition 1 did not appear on disk $Number (did the write finish?)" }
    return $p
}

function Get-BootDriveLetter {
    param([int]$Number)
    $p = Get-BootPartition $Number
    if (-not $p.DriveLetter -or [int][char]$p.DriveLetter -eq 0) {
        Add-PartitionAccessPath -DiskNumber $Number -PartitionNumber 1 -AssignDriveLetter -ErrorAction Stop | Out-Null
        for ($i = 0; $i -lt 20; $i++) {
            Start-Sleep -Milliseconds 500
            $p = Get-Partition -DiskNumber $Number -PartitionNumber 1 -ErrorAction SilentlyContinue
            if ($p -and $p.DriveLetter -and [int][char]$p.DriveLetter -ne 0) { break }
        }
    }
    if (-not $p -or -not $p.DriveLetter -or [int][char]$p.DriveLetter -eq 0) {
        throw "could not assign a drive letter to the boot partition"
    }
    return ("{0}:" -f $p.DriveLetter)
}

# -- list ---------------------------------------------------------------------

if ($Action -eq 'list') {
    $rows = Get-Disk |
        Where-Object { -not $_.IsSystem -and -not $_.IsBoot -and $_.BusType -in @('USB', 'SD', 'MMC') } |
        Select-Object Number,
            @{ n = 'SizeGiB'; e = { [math]::Round($_.Size / 1GB, 1) } },
            BusType, FriendlyName, OperationalStatus
    if (-not $rows) {
        Write-Host "No removable USB/SD disk found - insert the card and retry."
        exit 1
    }
    $rows | Format-Table -AutoSize | Out-String | Write-Host
    exit 0
}

# -- describe -----------------------------------------------------------------

if ($Action -eq 'describe') {
    if ($Disk -lt 0) { throw "-Disk is required" }
    $d = Assert-SafeDisk $Disk
    Write-Host ("Target : disk {0} - {1}, {2} GiB, {3}" -f $Disk, $d.FriendlyName,
        [math]::Round($d.Size / 1GB, 1), $d.BusType)
    exit 0
}

# -- write --------------------------------------------------------------------

if ($Action -eq 'write') {
    if ($Disk -lt 0) { throw "-Disk is required" }
    if (-not $Image -or -not (Test-Path -LiteralPath $Image)) { throw "image not found: $Image" }

    $d = Assert-SafeDisk $Disk
    Write-Host ("Disk   : {0} - {1}, {2} GiB, {3}" -f $Disk, $d.FriendlyName,
        [math]::Round($d.Size / 1GB, 1), $d.BusType)

    Set-Disk -Number $Disk -IsReadOnly $false -ErrorAction SilentlyContinue

    # Wipe the partition table so Windows releases every volume on the card.
    $script = Join-Path $env:TEMP ("flash_sd_diskpart_{0}.txt" -f $PID)
    Set-Content -LiteralPath $script -Value ("select disk {0}`r`nclean" -f $Disk) -Encoding ASCII
    & diskpart /s $script | Out-Null
    $rc = $LASTEXITCODE
    Remove-Item -LiteralPath $script -Force -ErrorAction SilentlyContinue
    if ($rc -ne 0) { throw "diskpart clean failed on disk $Disk (exit $rc)" }
    Start-Sleep -Milliseconds 750

    # Take the disk offline so Windows cannot re-claim a volume mid-write.
    try { Set-Disk -Number $Disk -IsOffline $true -ErrorAction Stop } catch { }

    $size = (Get-Item -LiteralPath $Image).Length
    $path = "\\.\PhysicalDrive$Disk"
    Write-Host ("Writing: {0:N0} MiB -> {1}" -f ($size / 1MB), $path)

    $src = [IO.File]::OpenRead($Image)
    $dst = $null
    try {
        for ($try = 0; $try -lt 6 -and -not $dst; $try++) {
            try {
                $dst = [IO.File]::Open($path, [IO.FileMode]::Open,
                    [IO.FileAccess]::Write, [IO.FileShare]::ReadWrite)
            }
            catch {
                if ($try -eq 5) { throw "cannot open $path for writing: $($_.Exception.Message)" }
                Start-Sleep -Seconds 1
            }
        }
        $buf = New-Object byte[] (4MB)
        $done = 0L
        while (($n = $src.Read($buf, 0, $buf.Length)) -gt 0) {
            $dst.Write($buf, 0, $n)
            $done += $n
            $pct = [int](($done * 100) / $size)
            Write-Progress -Activity "Writing SD card" `
                -Status ("{0:N0} / {1:N0} MiB" -f ($done / 1MB), ($size / 1MB)) `
                -PercentComplete $pct
        }
        if (($done % 512) -ne 0) {
            $pad = 512 - ($done % 512)
            $dst.Write((New-Object byte[] $pad), 0, $pad)
        }
        $dst.Flush($true)
        Write-Progress -Activity "Writing SD card" -Completed
    }
    finally {
        if ($dst) { $dst.Dispose() }
        $src.Dispose()
        try { Set-Disk -Number $Disk -IsOffline $false -ErrorAction Stop } catch { }
    }

    try { Update-Disk -Number $Disk -ErrorAction Stop } catch { }
    Invoke-Rescan
    Start-Sleep -Seconds 2
    Write-Host "Write  : done"
    exit 0
}

# -- provision ----------------------------------------------------------------

if ($Action -eq 'provision') {
    if ($Disk -lt 0) { throw "-Disk is required" }
    if (-not $Payload -or -not (Test-Path -LiteralPath $Payload)) { throw "payload archive missing: $Payload" }
    if ($User -notmatch '^[a-z_][a-z0-9_-]{0,31}$') { throw "invalid user name: $User" }
    if ($HostName -notmatch '^[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?$') { throw "invalid hostname: $HostName" }

    $boot = Get-BootDriveLetter $Disk
    Write-Host "Bootfs : $boot"
    $root = $boot + '\'

    # userconf.txt lets Raspberry Pi OS create the login before firstrun runs.
    # Only possible when OpenSSL is on PATH (Git for Windows ships it); the
    # firstrun.sh below creates the user anyway when it is not.
    $userconfWritten = $false
    try {
        $openssl = Get-Command openssl -ErrorAction Stop
        $hash = (& $openssl.Source passwd -6 $Password) -join ''
        if ($LASTEXITCODE -eq 0 -and $hash.Trim()) {
            Write-Text (Join-Path $root 'userconf.txt') ("{0}:{1}`n" -f $User, $hash.Trim())
            $userconfWritten = $true
        }
    }
    catch { }
    if (-not $userconfWritten) { Write-Host "Note   : OpenSSL not found - firstrun.sh will create the user" }

    Write-Text (Join-Path $root 'ssh') ''

    $firstrun = @'
#!/bin/bash
# Generated by tools/flash_sd.bat - runs once on first boot, then removes itself.
set -e
export PATH=/usr/sbin:/usr/bin:/sbin:/bin

NEW_HOST="{HOST}"
USER_NAME="{USER}"
USER_PASS='{PASS}'

if [ -f /boot/firmware/firstrun.sh ]; then
    BOOT=/boot/firmware
else
    BOOT=/boot
fi

if [ -x /usr/lib/raspberrypi-sys-mods/imager_custom ]; then
    /usr/lib/raspberrypi-sys-mods/imager_custom set_hostname "$NEW_HOST" || true
else
    echo "$NEW_HOST" > /etc/hostname
    sed -i "s/^127\.0\.1\.1.*/127.0.1.1\t$NEW_HOST/" /etc/hosts 2>/dev/null || true
fi

if ! id -u "$USER_NAME" >/dev/null 2>&1; then
    useradd -m -s /bin/bash "$USER_NAME" || true
fi
for g in sudo users video gpio i2c spi; do
    if getent group "$g" >/dev/null 2>&1; then
        usermod -aG "$g" "$USER_NAME" || true
    fi
done
echo "$USER_NAME:$USER_PASS" | chpasswd || true
systemctl enable ssh >/dev/null 2>&1 || true

# payload tarball staged on the FAT32 boot partition by flash_sd.bat
if [ -f "$BOOT/drone_payload.tar.gz" ]; then
    mkdir -p "/home/$USER_NAME/drone"
    tar -xzf "$BOOT/drone_payload.tar.gz" -C "/home/$USER_NAME/drone"
    rm -f "$BOOT/drone_payload.tar.gz"
fi
if [ -f "$BOOT/FIRST_BOOT.md" ]; then
    mkdir -p "/home/$USER_NAME/drone"
    mv -f "$BOOT/FIRST_BOOT.md" "/home/$USER_NAME/drone/FIRST_BOOT.md"
fi
if [ -d "/home/$USER_NAME" ]; then
    chown -R "$USER_NAME:$USER_NAME" "/home/$USER_NAME" 2>/dev/null || \
        chown -R "$USER_NAME" "/home/$USER_NAME" || true
fi

# drop our kernel-command-line hook, this script, then reboot into the real system
if [ -f "$BOOT/cmdline.txt" ]; then
    sed -i 's| systemd\.run=[^ ]*||g; s| systemd\.run_success_action=[^ ]*||g; s| systemd\.mask=[^ ]*||g; s| systemd\.unit=kernel-command-line\.target||g' "$BOOT/cmdline.txt" || true
fi
rm -f "$BOOT/firstrun.sh"
sync
reboot
'@

    $firstrun = $firstrun.Replace('{HOST}', $HostName)
    $firstrun = $firstrun.Replace('{USER}', $User)
    $firstrun = $firstrun.Replace('{PASS}', $Password.Replace("'", "'\''"))
    Write-Text (Join-Path $root 'firstrun.sh') $firstrun

    $runbook = @'
# First boot on the Pi - stream test runbook (Pi to laptop)

Login: `ssh {{USER}}@{{HOST}}.local` (or the router DHCP IP),
password `{{PW}}` - change it with `passwd`. Ethernet into the
router, DHCP. Project: `~/drone` (app in `~/drone/object_tracking`).

## 1. Quick stream test - apt only, no pip (needs internet on the Pi)

    sudo apt update
    sudo apt install -y python3-opencv python3-numpy python3-scipy python3-gi \
        gir1.2-gstreamer-1.0 gstreamer1.0-tools gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly \
        gstreamer1.0-plugins-bad gstreamer1.0-libav v4l-utils

Sanity checks (all must pass):

    cd ~/drone/object_tracking
    python3 -c "import cv2; print(cv2.__version__, hasattr(cv2,'TrackerCSRT_create'))"
    python3 -c "from scipy.optimize import linear_sum_assignment; print('scipy OK')"
    python3 -c "import gi; gi.require_version('Gst','1.0'); from gi.repository import Gst; print('GStreamer OK')"
    for e in v4l2h264enc x264enc rtph264pay udpsink h264parse avdec_h264; do
        gst-inspect-1.0 "$e" >/dev/null 2>&1 && echo "$e OK" || echo "$e MISSING"; done

Offline self-test (no camera): `python3 tools/selftest.py` -> RESULT: PASS

## 2. Stream demo (no camera needed)

    python3 tools/make_test_video.py /tmp/ball.mp4 2400
    python3 run.py --source /tmp/ball.mp4 --headless --tracker kcf \
        --roi 294,214,52,52 --detector none \
        --stream-port 8080 --udp-host {{LAPTOP}} --udp-port 5600

Live camera instead: `--source /dev/video0` (check `v4l2-ctl --list-devices`).

## 3. Laptop receiver

    gst-launch-1.0 udpsrc port=5600 \
      caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" \
      ! rtpjitterbuffer latency=100 drop-on-latency=true \
      ! rtph264depay ! h264parse ! avdec_h264 \
      ! videoconvert ! autovideosink sync=false

or `ffplay -fflags nobuffer -flags low_delay -framedrop -protocol_whitelist
file,udp,rtp tools/stream.sdp` (Windows: the FFmpeg build's ffplay.exe), then
open `http://<PI_IP>:8080`.

## 4. Full stack (YOLO + click-to-track + MAVLink)

Follow `PI_SETUP.md` section 3 (venv). If pip to PyPI is flaky, install the
lean set first (`pymavlink pytest ruff` with `--no-cache-dir --timeout 60
--retries 8`) and add ultralytics separately. The full pytest suite (26
tests) then runs on the Pi: `.venv/bin/python -m pytest -q`.

Known bench behaviour: the Pi 4 hardware encoder v4l2h264enc fails at
runtime on Trixie and the app falls back to x264enc (35 fps at 640x480).
'@

    $runbook = $runbook.Replace('{{USER}}', $User)
    $runbook = $runbook.Replace('{{HOST}}', $HostName)
    $runbook = $runbook.Replace('{{PW}}', $Password)
    $runbook = $runbook.Replace('{{LAPTOP}}', $LaptopIp)
    Write-Text (Join-Path $root 'FIRST_BOOT.md') $runbook

    Copy-Item -LiteralPath $Payload -Destination (Join-Path $root 'drone_payload.tar.gz') -Force

    # Raspberry Pi OS only runs firstrun.sh when cmdline.txt asks systemd to.
    $cmdPath = Join-Path $root 'cmdline.txt'
    if (Test-Path -LiteralPath $cmdPath) {
        try { (Get-Item -LiteralPath $cmdPath -Force).IsReadOnly = $false } catch { }
        $line = ([IO.File]::ReadAllText($cmdPath)).Trim()
        if ($line -notmatch 'systemd\.run=') {
            $line += ' systemd.run=/boot/firmware/firstrun.sh systemd.run_success_action=reboot systemd.mask=userconfig.service systemd.unit=kernel-command-line.target'
            Write-Text $cmdPath ($line + "`n")
        }
    }
    else {
        Write-Host "WARN   : cmdline.txt not found; firstrun.sh will not run"
    }

    try { Write-VolumeCache -DriveLetter $boot.Substring(0, 1) -ErrorAction Stop } catch { }
    Write-Host "Config : user=$User hostname=$HostName ssh=on"
    Write-Host "Payload: drone_payload.tar.gz -> /home/$User/drone (unpacked on first boot)"
    exit 0
}

# -- eject --------------------------------------------------------------------

if ($Action -eq 'eject') {
    if ($Drive) {
        $letter = $Drive
    }
    elseif ($Disk -ge 0) {
        $letter = Get-BootDriveLetter $Disk
    }
    else { throw "eject needs -Drive or -Disk" }

    $letter = $letter.Substring(0, 1).ToUpper() + ':'
    try { Write-VolumeCache -DriveLetter $letter.Substring(0, 1) -ErrorAction Stop } catch { }

    $shell = New-Object -ComObject Shell.Application
    $item = $shell.Namespace(17).ParseName($letter)
    if ($item) {
        $verbs = @($item.Verbs() | ForEach-Object { ($_.Name -replace '&', '').Trim() })
        if ($verbs -contains 'Eject') {
            try {
                $item.InvokeVerb('Eject')
                Write-Host "Ejected: $letter (safe to remove)"
            }
            catch {
                Write-Host "Flushed: $letter (eject failed; safe to remove now)"
            }
        }
        else {
            Write-Host "Flushed: $letter (no Eject verb; safe to remove now)"
        }
    }
    else {
        Write-Host "WARN   : could not find $letter to eject; close Explorer, then remove it"
    }
    exit 0
}
