# ============================================================
# DRONE RF DETECTOR — Full Setup Script
# BladeRF 2.0 micro xA4 | Windows 10/11
# ============================================================
# Run this as Administrator on the target machine:
#
#   Right-click PowerShell → Run as Administrator
#   cd to this folder
#   Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
#   .\setup.ps1
#
# What this script does:
#   1. Checks for Administrator privileges
#   2. Installs Chocolatey (Windows package manager)
#   3. Installs Python 3.11 via Chocolatey
#   4. Downloads and installs BladeRF Windows installer
#      (driver + CLI tools + DLLs)
#   5. Installs Python packages via pip
#   6. Verifies the installation
#   7. Prints a clear success/failure summary
# ============================================================

param(
    [switch]$SkipBladeRF,   # Use if BladeRF driver already installed
    [switch]$SkipPython,    # Use if Python already installed
    [switch]$NoFreeze       # Skip PyInstaller (don't build .exe)
)

$ErrorActionPreference = "Stop"

# ── Colour helpers ────────────────────────────────────────────────────────
function Write-Ok   { param($msg) Write-Host "  [OK]   $msg" -ForegroundColor Green  }
function Write-Warn { param($msg) Write-Host "  [WARN] $msg" -ForegroundColor Yellow }
function Write-Fail { param($msg) Write-Host "  [FAIL] $msg" -ForegroundColor Red    }
function Write-Info { param($msg) Write-Host "  [....] $msg" -ForegroundColor Cyan   }
function Write-Head { param($msg)
    Write-Host ""
    Write-Host ("  " + ("─" * 56)) -ForegroundColor DarkGray
    Write-Host "  $msg" -ForegroundColor White
    Write-Host ("  " + ("─" * 56)) -ForegroundColor DarkGray
}

# ── Banner ────────────────────────────────────────────────────────────────
Write-Host ""
Write-Host "  ╔══════════════════════════════════════════════════════╗" -ForegroundColor Cyan
Write-Host "  ║   DRONE RF DETECTOR — SETUP                         ║" -ForegroundColor Cyan
Write-Host "  ║   BladeRF 2.0 micro xA4 | Windows 10/11             ║" -ForegroundColor Cyan
Write-Host "  ╚══════════════════════════════════════════════════════╝" -ForegroundColor Cyan
Write-Host ""

# ── Step 0: Admin check ───────────────────────────────────────────────────
Write-Head "Step 0: Checking privileges"
$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator)

if (-not $isAdmin) {
    Write-Fail "Not running as Administrator."
    Write-Host "  Please right-click PowerShell and choose 'Run as Administrator'."
    exit 1
}
Write-Ok "Running as Administrator."

# ── Step 1: Chocolatey ───────────────────────────────────────────────────
Write-Head "Step 1: Chocolatey (Windows package manager)"

if (Get-Command choco -ErrorAction SilentlyContinue) {
    Write-Ok "Chocolatey already installed."
} else {
    Write-Info "Installing Chocolatey..."
    try {
        Set-ExecutionPolicy Bypass -Scope Process -Force
        [System.Net.ServicePointManager]::SecurityProtocol = [System.Net.ServicePointManager]::SecurityProtocol -bor 3072
        Invoke-Expression ((New-Object System.Net.WebClient).DownloadString('https://community.chocolatey.org/install.ps1'))
        # Reload PATH so choco is available immediately
        $env:PATH = [System.Environment]::GetEnvironmentVariable("PATH", "Machine") + ";" + `
                    [System.Environment]::GetEnvironmentVariable("PATH", "User")
        Write-Ok "Chocolatey installed."
    } catch {
        Write-Fail "Chocolatey installation failed: $_"
        Write-Host "  Install manually from https://chocolatey.org/install then re-run."
        exit 1
    }
}

# ── Step 2: Python ────────────────────────────────────────────────────────
Write-Head "Step 2: Python 3.11"

if ($SkipPython) {
    Write-Info "Skipping Python install (--SkipPython flag set)."
} elseif (Get-Command python -ErrorAction SilentlyContinue) {
    $pyver = python --version 2>&1
    Write-Ok "Python already installed: $pyver"
} else {
    Write-Info "Installing Python 3.11..."
    try {
        choco install python311 -y --no-progress 2>&1 | Out-Null
        # Reload PATH
        $env:PATH = [System.Environment]::GetEnvironmentVariable("PATH", "Machine") + ";" + `
                    [System.Environment]::GetEnvironmentVariable("PATH", "User")
        Write-Ok "Python installed."
    } catch {
        Write-Fail "Python installation failed: $_"
        exit 1
    }
}

# Verify Python
try {
    $pyver = python --version 2>&1
    Write-Ok "Python available: $pyver"
} catch {
    Write-Fail "Python not found in PATH after install. Restart PowerShell and re-run."
    exit 1
}

# ── Step 3: BladeRF Driver + CLI ──────────────────────────────────────────
Write-Head "Step 3: BladeRF Windows Driver + CLI"

# Check if already installed by looking for bladeRF-cli
$bladerf_cli = "C:\Program Files\bladeRF\bladeRF-cli.exe"
$bladerf_dll = "C:\Program Files\bladeRF\x64\bladerf.dll"

if ($SkipBladeRF) {
    Write-Info "Skipping BladeRF driver install (--SkipBladeRF flag set)."
} elseif ((Test-Path $bladerf_cli) -and (Test-Path $bladerf_dll)) {
    Write-Ok "BladeRF driver already installed."
} else {
    Write-Info "Downloading BladeRF Windows installer..."

    # Nuand's official release page — check for latest at:
    # https://www.nuand.com/bladerf-software-downloads/
    # The URL below points to a recent stable release.
    $bladerf_installer_url = "https://www.nuand.com/windows_installers/bladerf-win-installer-2023.02.exe"
    $installer_path = "$env:TEMP\bladerf_installer.exe"

    try {
        Write-Info "Downloading from Nuand.com..."
        Invoke-WebRequest -Uri $bladerf_installer_url -OutFile $installer_path -UseBasicParsing
        Write-Ok "Downloaded."
    } catch {
        Write-Warn "Automatic download failed. Manual steps:"
        Write-Host ""
        Write-Host "  1. Go to: https://www.nuand.com/bladerf-software-downloads/"
        Write-Host "  2. Download the Windows installer (.exe)"
        Write-Host "  3. Run the installer"
        Write-Host "  4. Re-run this script with -SkipBladeRF flag"
        Write-Host ""
        Write-Host "  Alternatively, copy your bladeRF installer manually and run:"
        Write-Host "  .\bladerf_installer.exe /S"
        Write-Host ""
        Read-Host "Press Enter to continue after manual install (or Ctrl+C to abort)"
    }

    if (Test-Path $installer_path) {
        Write-Info "Running BladeRF installer silently..."
        Write-Warn "A UAC prompt may appear — click Yes if it does."
        try {
            Start-Process -FilePath $installer_path -ArgumentList "/S" -Wait
            Write-Ok "BladeRF driver installed."
        } catch {
            Write-Fail "Installer failed: $_"
            Write-Host "  Try running the installer manually: $installer_path"
            exit 1
        }
    }
}

# Verify BladeRF DLL
if (Test-Path $bladerf_dll) {
    Write-Ok "bladerf.dll found at: $bladerf_dll"
} else {
    Write-Warn "bladerf.dll not found at expected path."
    Write-Warn "Install may be in a different location."
    Write-Warn "Update BLADERF_DLL_PATH in your detector scripts if needed."
}

# Add BladeRF to PATH if not already there
$bladerf_bin = "C:\Program Files\bladeRF\x64"
if ($env:PATH -notlike "*bladeRF*") {
    Write-Info "Adding BladeRF to system PATH..."
    $currentPath = [System.Environment]::GetEnvironmentVariable("PATH", "Machine")
    [System.Environment]::SetEnvironmentVariable("PATH", "$currentPath;$bladerf_bin", "Machine")
    $env:PATH = "$env:PATH;$bladerf_bin"
    Write-Ok "BladeRF added to PATH."
} else {
    Write-Ok "BladeRF already in PATH."
}

# ── Step 4: pip upgrade ───────────────────────────────────────────────────
Write-Head "Step 4: Upgrading pip"
try {
    python -m pip install --upgrade pip --quiet
    Write-Ok "pip upgraded."
} catch {
    Write-Warn "pip upgrade failed (non-fatal). Continuing."
}

# ── Step 5: Python packages ───────────────────────────────────────────────
Write-Head "Step 5: Installing Python packages"

$script_dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$req_file   = Join-Path $script_dir "requirements.txt"

if (-not (Test-Path $req_file)) {
    Write-Fail "requirements.txt not found at: $req_file"
    Write-Host "  Make sure requirements.txt is in the same folder as setup.ps1"
    exit 1
}

Write-Info "Installing from requirements.txt..."
try {
    python -m pip install -r $req_file
    Write-Ok "Python packages installed."
} catch {
    Write-Fail "Package installation failed: $_"
    Write-Host "  Check your internet connection and try again."
    exit 1
}

# ── Step 6: PyInstaller (build .exe) ─────────────────────────────────────
Write-Head "Step 6: Building standalone .exe (optional)"

if ($NoFreeze) {
    Write-Info "Skipping .exe build (--NoFreeze flag set)."
} else {
    Write-Info "Installing PyInstaller..."
    python -m pip install pyinstaller --quiet

    # Find the main detector script
    $detector_script = Join-Path $script_dir "drone_rf_detector_v3.py"
    $cal_script      = Join-Path $script_dir "aoa_calibration.py"
    $coherence_script = Join-Path $script_dir "bladerf_coherence_test.py"

    # bladerf DLL path — must be bundled into the .exe
    $dll_path  = "C:\Program Files\bladeRF\x64\bladerf.dll"
    $dll_path2 = "C:\Program Files\bladeRF\x64\bladerf_backend_libusb.dll"

    function Build-Exe {
        param($script, $name)
        if (-not (Test-Path $script)) {
            Write-Warn "Script not found, skipping: $script"
            return
        }
        Write-Info "Building $name.exe..."

        $add_data = ""
        $add_binary = ""

        if (Test-Path $dll_path) {
            $add_binary = "--add-binary `"${dll_path};.`""
        }
        if (Test-Path $dll_path2) {
            $add_binary += " --add-binary `"${dll_path2};.`""
        }

        $cmd = "python -m PyInstaller --onefile --console --name `"$name`" $add_binary `"$script`""
        Write-Info "Running: $cmd"
        Invoke-Expression $cmd

        $exe_path = Join-Path $script_dir "dist\${name}.exe"
        if (Test-Path $exe_path) {
            # Move exe to script directory for easy access
            Copy-Item $exe_path -Destination $script_dir -Force
            Write-Ok "Built: ${name}.exe"
        } else {
            Write-Warn "Build may have failed — check dist/ folder."
        }
    }

    Build-Exe $detector_script   "drone_rf_detector"
    Build-Exe $cal_script        "aoa_calibration"
    Build-Exe $coherence_script  "bladerf_coherence_test"
}

# ── Step 7: Verification ──────────────────────────────────────────────────
Write-Head "Step 7: Verification"

$checks = @()

# Python
try {
    $v = python --version 2>&1
    $checks += @{ name="Python";  ok=$true;  note=$v }
} catch {
    $checks += @{ name="Python";  ok=$false; note="Not found in PATH" }
}

# pip
try {
    $v = python -m pip --version 2>&1
    $checks += @{ name="pip";     ok=$true;  note=$v }
} catch {
    $checks += @{ name="pip";     ok=$false; note="Not working" }
}

# numpy
try {
    python -c "import numpy; print(numpy.__version__)" 2>&1 | Out-Null
    $checks += @{ name="numpy";   ok=$true;  note="" }
} catch {
    $checks += @{ name="numpy";   ok=$false; note="import failed" }
}

# bladerf python
try {
    $result = python -c "import bladerf; print('ok')" 2>&1
    if ($result -match "ok") {
        $checks += @{ name="bladerf (Python)"; ok=$true;  note="" }
    } else {
        $checks += @{ name="bladerf (Python)"; ok=$false; note=$result }
    }
} catch {
    $checks += @{ name="bladerf (Python)"; ok=$false; note="import failed" }
}

# bladerf DLL
$dll_exists = Test-Path $bladerf_dll
$checks += @{ name="bladerf.dll"; ok=$dll_exists; note=$bladerf_dll }

# bladerf CLI
$cli_exists = Test-Path $bladerf_cli
$checks += @{ name="bladeRF-cli.exe"; ok=$cli_exists; note=$bladerf_cli }

# Print check results
Write-Host ""
foreach ($c in $checks) {
    if ($c.ok) {
        $notestr = if ($c.note) { " — $($c.note)" } else { "" }
        Write-Ok "$($c.name)$notestr"
    } else {
        Write-Fail "$($c.name) — $($c.note)"
    }
}

$all_ok = ($checks | Where-Object { -not $_.ok }).Count -eq 0

Write-Host ""
if ($all_ok) {
    Write-Host "  ╔══════════════════════════════════════════════════════╗" -ForegroundColor Green
    Write-Host "  ║   SETUP COMPLETE — All checks passed.               ║" -ForegroundColor Green
    Write-Host "  ╚══════════════════════════════════════════════════════╝" -ForegroundColor Green
    Write-Host ""
    Write-Host "  Next steps:" -ForegroundColor White
    Write-Host "  1. Plug in your BladeRF 2.0 micro via USB 3.0"
    Write-Host "  2. Run:  python drone_rf_detector_v3.py"
    Write-Host "     Or if .exe was built:  drone_rf_detector.exe"
    Write-Host ""
    Write-Host "  FPGA image: copy your .rbf file to the same folder and"
    Write-Host "  update FPGA_IMAGE path in the detector script."
    Write-Host ""
} else {
    Write-Host "  ╔══════════════════════════════════════════════════════╗" -ForegroundColor Yellow
    Write-Host "  ║   SETUP INCOMPLETE — Some checks failed.            ║" -ForegroundColor Yellow
    Write-Host "  ╚══════════════════════════════════════════════════════╝" -ForegroundColor Yellow
    Write-Host ""
    Write-Host "  Fix the failed items above and re-run setup.ps1"
    Write-Host "  or install missing components manually."
    Write-Host ""
}
