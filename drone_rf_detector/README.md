# DRONE RF DETECTOR — Deployment Guide
## BladeRF 2.0 micro xA4

---

## What's in This Folder

```
your_folder/
│
├── setup.ps1                    ← Run this FIRST on any new machine
├── requirements.txt             ← Python package list (used by setup.ps1)
│
├── drone_rf_detector_v3.py      ← Main detector
├── aoa_calibration.py           ← AoA boresight calibration tool
├── bladerf_coherence_test.py    ← MIMO coherence diagnostic
│
└── hostedxA4-latest.rbf         ← Your FPGA image (copy this in)
```

---

## Setting Up on a New Machine (Nothing Pre-Installed)

### Requirements
- Windows 10 or Windows 11
- Internet connection (for downloads)
- USB 3.0 port

### Step 1 — Copy this folder to the new machine
Use a USB drive. Copy the entire folder.

### Step 2 — Run the setup script as Administrator

Open PowerShell as Administrator:
- Press Win+X → "Windows PowerShell (Admin)"  
  or  
- Search "PowerShell" → Right-click → Run as Administrator

Then run:
```powershell
cd "C:\path\to\your\folder"
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\setup.ps1
```

This will install:
- Chocolatey (Windows package manager)
- Python 3.11
- BladeRF Windows driver + CLI tools
- All Python packages from requirements.txt
- (Optional) Build standalone .exe files via PyInstaller

### Step 3 — Copy your FPGA image
Copy `hostedxA4-latest.rbf` into the same folder.  
The scripts expect it at the path set in `FPGA_IMAGE` inside each `.py` file.  
Update that path if you put it elsewhere.

### Step 4 — Plug in your BladeRF and run
```
python drone_rf_detector_v3.py
```
Or if setup built an exe:
```
drone_rf_detector.exe
```

---

## Setup Script Flags

| Flag | Use when |
|---|---|
| `-SkipBladeRF` | BladeRF driver already installed |
| `-SkipPython` | Python already installed |
| `-NoFreeze` | Skip building .exe (faster, Python required to run) |

Example:
```powershell
.\setup.ps1 -SkipPython -NoFreeze
```

---

## The Two-Part Dependency Problem

Most software only needs `pip install`. This project has a second dependency
that pip cannot handle: the BladeRF Windows driver (`bladerf.dll`).

| Dependency | How installed |
|---|---|
| Python packages (numpy, etc.) | `pip install -r requirements.txt` |
| BladeRF driver + DLL | Windows installer from Nuand — `setup.ps1` handles this |

This is why `setup.ps1` exists — `requirements.txt` alone is not enough.

---

## If You Already Have Python

Run just the pip install:
```powershell
pip install -r requirements.txt
```
Then install the BladeRF driver manually from:  
https://www.nuand.com/bladerf-software-downloads/

---

## Standalone .exe (No Python Required on Target)

If setup.ps1 ran successfully with PyInstaller, you'll find:
- `drone_rf_detector.exe`
- `aoa_calibration.exe`
- `bladerf_coherence_test.exe`

These bundle Python and all packages. The target machine still needs
the BladeRF **driver** installed (setup.ps1 step 3), but does **not**
need Python installed.

To build the .exe manually on any machine that has the full setup:
```powershell
python -m pip install pyinstaller
python -m PyInstaller --onefile --console --name "drone_rf_detector" `
    --add-binary "C:\Program Files\bladeRF\x64\bladerf.dll;." `
    drone_rf_detector_v3.py
```

---

## Updating the FPGA Image Path

Each `.py` file has this line near the top:
```python
FPGA_IMAGE = r"C:/Users/User/CUAS_RF/hostedxA4-latest.rbf"
```
Change this to wherever your `.rbf` file is on the new machine.  
Easiest approach: put the `.rbf` in the same folder as the scripts, then:
```python
import os
FPGA_IMAGE = os.path.join(os.path.dirname(__file__), "hostedxA4-latest.rbf")
```
This makes the path relative and portable across machines automatically.

---

## Troubleshooting

**`ModuleNotFoundError: No module named 'bladerf'`**  
→ `pip install bladerf` — or re-run `setup.ps1`

**`OSError: bladerf.dll not found`**  
→ BladeRF driver not installed, or DLL not in PATH.  
   Run `setup.ps1` or install from https://www.nuand.com/bladerf-software-downloads/

**`BladeRFError: No devices found`**  
→ BladeRF not plugged in, or wrong USB port (use USB 3.0).  
   Also try: open Device Manager and check for unknown devices.

**FPGA not loading**  
→ Check `FPGA_IMAGE` path in the script. File must exist at that path.

**Script runs but immediately crashes**  
→ Run `bladeRF-cli -p` in PowerShell — if it finds the device, the  
   driver is working. Then check the Python error traceback.
