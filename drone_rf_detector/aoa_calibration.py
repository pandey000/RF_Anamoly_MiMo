"""
=============================================================================
AOA BORESIGHT CALIBRATION TOOL — BladeRF 2.0 micro xA4
=============================================================================

PURPOSE
--------
Measure the intrinsic phase offset between RX1 and RX2 on your specific
BladeRF unit, so you can correct for it in the detector.

This offset exists because:
  - PCB traces from AD9361 to SMA connectors are not exactly equal length
  - Your antenna cables may not be exactly equal length
  - The AD9361's two RX paths have slight manufacturing variation

HOW TO USE
-----------
1. Find a stable, known-frequency signal source.
   Best option: your phone's WiFi hotspot.
   - Go to phone Settings → Hotspot → Advanced
   - Set it to a specific channel (e.g. channel 6 = 2437 MHz)
   - Note the exact centre frequency

2. Place the signal source directly in front of your antenna pair,
   at BORESIGHT — meaning the source is in the plane that is
   perpendicular to the line connecting your two antennas.
   True bearing = 0°.

3. Run this script, enter the frequency when prompted.

4. The script measures what angle IT thinks the signal is at.
   Since you know it's really at 0°, any deviation is your offset.

   Example:
     True bearing:     0°  (you placed it at boresight)
     Measured bearing: +23.4°
     → Calibration offset = +23.4° = 0.408 rad
     → Set AOA_PHASE_CAL_RAD = 0.408 in drone_rf_detector_v3.py

5. Optionally verify: move source to known +45° and -45° positions
   and confirm the corrected readings match.

PHYSICAL SETUP REMINDER
------------------------
- Antenna separation d ≤ λ/2 at your target frequency
  λ/2 at 2.437 GHz = 61.5mm
  (shorter is fine, just reduces angular resolution)
- Both antennas identical model, same cable length
- Keep the source at least 2–3 metres away (far-field condition)
- Outdoors or away from reflective surfaces for cleanest result

=============================================================================
"""

import os
import sys
import time
import math
import numpy as np
from datetime import datetime

# ── ENV ────────────────────────────────────────────────────────────────────
sys.path.insert(0, os.getcwd())
os.add_dll_directory(r"C:/Program Files/bladeRF/x64")

from bladerf import _bladerf
import bladerf

# ══════════════════════════════════════════════════════════════════════════
#  HARDWARE DEFAULTS — adjust if needed
# ══════════════════════════════════════════════════════════════════════════

FPGA_IMAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hostedxA4-latest.rbf")
# FPGA_IMAGE      = r"C:/Users/User/CUAS_RF/hostedxA4-latest.rbf"
SAMPLE_RATE     = 20_000_000      # 20 MSPS
FFT_SIZE        = 4096            # Higher than detector for finer bin resolution
BUFFER_SAMPLES  = 8192
RX_GAIN_DB      = 25              # Moderate gain — we want clean signal, not max

# Antenna separation in metres — measure yours accurately
#AOA_BASELINE_M  = 0.062           # 62mm default
AOA_BASELINE_M  = 0.042

C_MS            = 3e8             # speed of light

# How many frames to average for the phase estimate
# More = more stable but takes longer
CAPTURE_FRAMES  = 200

# ══════════════════════════════════════════════════════════════════════════
#  WIFI CHANNEL MAP — for easy lookup
# ══════════════════════════════════════════════════════════════════════════

WIFI_CHANNELS = {
    1:  2_412_000_000,
    2:  2_417_000_000,
    3:  2_422_000_000,
    4:  2_427_000_000,
    5:  2_432_000_000,
    6:  2_437_000_000,
    7:  2_442_000_000,
    8:  2_447_000_000,
    9:  2_452_000_000,
    10: 2_457_000_000,
    11: 2_462_000_000,
    12: 2_467_000_000,
    13: 2_472_000_000,
}

# ══════════════════════════════════════════════════════════════════════════
#  HELPERS
# ══════════════════════════════════════════════════════════════════════════

def freq_axis(center_hz, n_bins, sr):
    return np.linspace(center_hz - sr/2, center_hz + sr/2, n_bins, endpoint=False)


def deinterleave_mimo(raw_bytes):
    """
    RX_X2 interleave format: I1 Q1 I2 Q2 I1 Q1 I2 Q2 ...
    Returns two complex float32 arrays.
    """
    iq = np.frombuffer(raw_bytes, dtype=np.int16).astype(np.float32) / 2048.0
    return (iq[0::4] + 1j * iq[1::4]), (iq[2::4] + 1j * iq[3::4])


def circular_mean_deg(angles_deg):
    """Mean of angles in degrees, handles ±180 wrap correctly."""
    rad = np.radians(angles_deg)
    return float(np.degrees(np.angle(np.mean(np.exp(1j * rad)))))


def snr_db(signal_bin_power, background_bins_power):
    """Estimate SNR in dB from FFT bin powers."""
    noise_floor = np.median(background_bins_power)
    return 10 * np.log10((signal_bin_power / (noise_floor + 1e-12)) + 1e-12)


# ══════════════════════════════════════════════════════════════════════════
#  PHASE MEASUREMENT ENGINE
# ══════════════════════════════════════════════════════════════════════════

def measure_phase_at_freq(sdr, target_freq_hz, center_hz, window, buf,
                          n_frames, verbose=True):
    """
    Capture n_frames of MIMO IQ data and compute the mean phase difference
    between RX1 and RX2 at target_freq_hz.

    Returns:
        phase_mean_rad  : mean phase difference (radians)
        phase_std_rad   : std deviation of frame-by-frame estimates
        snr_estimate_db : estimated SNR at target bin
        per_frame_phases: list of all per-frame phase estimates (for diagnostics)
    """
    freqs      = freq_axis(center_hz, FFT_SIZE, SAMPLE_RATE)
    target_bin = int(np.argmin(np.abs(freqs - target_freq_hz)))

    # Bins around target for SNR estimation (exclude ±5 bins around target)
    noise_range = list(range(max(0, target_bin-50), max(0, target_bin-5))) + \
                  list(range(min(FFT_SIZE-1, target_bin+5), min(FFT_SIZE, target_bin+50)))

    per_frame_phases = []
    per_frame_snr    = []

    if verbose:
        print(f"\n  [CAL] Capturing {n_frames} frames at {target_freq_hz/1e6:.3f} MHz...")
        print(f"        Target bin: {target_bin}  "
              f"({freqs[target_bin]/1e6:.3f} MHz)")

    for i in range(n_frames):
        sdr.sync_rx(buf, BUFFER_SAMPLES)
        s1, s2 = deinterleave_mimo(buf)

        n = min(len(s1), len(s2), FFT_SIZE)
        s1w = s1[:n] * window[:n]
        s2w = s2[:n] * window[:n]

        fft1 = np.fft.fftshift(np.fft.fft(s1w, n=FFT_SIZE))
        fft2 = np.fft.fftshift(np.fft.fft(s2w, n=FFT_SIZE))

        # Cross-spectrum at target bin
        cross = fft1[target_bin] * np.conj(fft2[target_bin])
        phase = np.angle(cross)
        per_frame_phases.append(phase)

        # SNR
        pwr_signal = np.abs(fft1[target_bin]) ** 2
        pwr_noise  = np.array([np.abs(fft1[b])**2 for b in noise_range])
        per_frame_snr.append(snr_db(pwr_signal, pwr_noise))

        if verbose and (i+1) % 20 == 0:
            running_mean = np.degrees(np.angle(
                np.mean(np.exp(1j * np.array(per_frame_phases)))
            ))
            print(f"        Frame {i+1:3d}/{n_frames} — "
                  f"running Δφ mean: {running_mean:+.2f}°  "
                  f"SNR: {np.mean(per_frame_snr):.1f} dB")

    # Circular statistics
    complex_mean  = np.mean(np.exp(1j * np.array(per_frame_phases)))
    phase_mean    = np.angle(complex_mean)
    phase_std     = np.std(per_frame_phases)   # approximate, good enough
    mean_snr      = float(np.mean(per_frame_snr))

    return phase_mean, phase_std, mean_snr, per_frame_phases


def phase_to_bearing(phase_rad, freq_hz, baseline_m, cal_offset_rad=0.0):
    """
    Convert measured phase difference to bearing angle.

    Δφ = 2π * d * sin(θ) / λ
    → sin(θ) = Δφ * λ / (2π * d)
    → θ = arcsin(...)

    Returns bearing in degrees, or None if out of valid range.
    """
    corrected_phase = phase_rad - cal_offset_rad
    # Wrap to [-π, π]
    corrected_phase = (corrected_phase + math.pi) % (2 * math.pi) - math.pi

    wavelength = C_MS / freq_hz
    sin_theta  = corrected_phase * wavelength / (2 * math.pi * baseline_m)

    if abs(sin_theta) > 1.0:
        return None, sin_theta   # phase wrapped — baseline too wide or wrong freq

    bearing_deg = math.degrees(math.asin(sin_theta))
    return bearing_deg, sin_theta


# ══════════════════════════════════════════════════════════════════════════
#  SDR INIT
# ══════════════════════════════════════════════════════════════════════════

def init_bladerf_mimo():
    sdr = bladerf.BladeRF()

    if not sdr.is_fpga_configured():
        print(f"[INIT] Loading FPGA: {FPGA_IMAGE}")
        sdr.load_fpga(FPGA_IMAGE)
    else:
        print("[INIT] FPGA already configured.")

    ch0 = sdr.Channel(bladerf.CHANNEL_RX(0))
    ch1 = sdr.Channel(bladerf.CHANNEL_RX(1))

    for ch in (ch0, ch1):
        ch.sample_rate = SAMPLE_RATE
        ch.bandwidth   = SAMPLE_RATE
        ch.gain        = RX_GAIN_DB

    sdr.sync_config(
        layout         = _bladerf.ChannelLayout.RX_X2,
        fmt            = _bladerf.Format.SC16_Q11,
        num_buffers    = 16,
        buffer_size    = BUFFER_SAMPLES,
        num_transfers  = 8,
        stream_timeout = 5000
    )

    ch0.enable = True
    ch1.enable = True
    print(f"[INIT] MIMO ready. SR={SAMPLE_RATE/1e6:.0f} MSPS  Gain={RX_GAIN_DB} dB\n")
    return sdr, ch0, ch1


# ══════════════════════════════════════════════════════════════════════════
#  INPUT HELPERS
# ══════════════════════════════════════════════════════════════════════════

def get_target_frequency():
    print("=" * 60)
    print("  AOA BORESIGHT CALIBRATION TOOL")
    print("  BladeRF 2.0 micro xA4")
    print("=" * 60)
    print()
    print("  WiFi channel reference:")
    print("  " + "  ".join([f"Ch{k}={v/1e6:.0f}MHz" for k, v in WIFI_CHANNELS.items()]))
    print()
    print("  Enter your signal source frequency.")
    print("  You can enter:")
    print("    - WiFi channel number  (e.g.  6  )")
    print("    - Frequency in MHz     (e.g.  2437  )")
    print("    - Frequency in GHz     (e.g.  2.437 )")
    print()

    while True:
        raw = input("  Frequency / Channel: ").strip()

        try:
            val = float(raw)

            # Decide what was entered
            if 1 <= val <= 13 and val == int(val):
                # WiFi channel number
                freq_hz = WIFI_CHANNELS[int(val)]
                print(f"  → WiFi channel {int(val)} = {freq_hz/1e6:.1f} MHz")
                return freq_hz

            elif 2400 <= val <= 2500:
                # MHz entry
                freq_hz = val * 1e6
                print(f"  → {freq_hz/1e6:.3f} MHz")
                return freq_hz

            elif 2.4 <= val <= 2.5:
                # GHz entry
                freq_hz = val * 1e9
                print(f"  → {freq_hz/1e6:.3f} MHz")
                return freq_hz

            else:
                print("  ! Unrecognised input. Enter a channel (1–13), "
                      "frequency in MHz (e.g. 2437), or GHz (e.g. 2.437).")

        except ValueError:
            print("  ! Please enter a number.")


def get_antenna_separation():
    print()
    print(f"  Antenna separation (current default: {AOA_BASELINE_M*1000:.1f} mm)")
    raw = input("  Press Enter to keep default, or enter separation in mm: ").strip()

    if raw == "":
        return AOA_BASELINE_M

    try:
        mm = float(raw)
        m  = mm / 1000.0
        print(f"  → Using {mm:.1f} mm")
        return m
    except ValueError:
        print(f"  ! Invalid, using default {AOA_BASELINE_M*1000:.1f} mm")
        return AOA_BASELINE_M


def get_existing_cal():
    print()
    print("  Existing calibration offset (if any).")
    print("  Enter 0 if you have not calibrated yet.")
    raw = input("  Current AOA_PHASE_CAL_RAD value [0.0]: ").strip()

    if raw == "":
        return 0.0
    try:
        return float(raw)
    except ValueError:
        return 0.0


# ══════════════════════════════════════════════════════════════════════════
#  MAIN CALIBRATION ROUTINE
# ══════════════════════════════════════════════════════════════════════════

def run_calibration():

    # ── Get parameters ─────────────────────────────────────────────────────
    target_freq_hz = get_target_frequency()
    baseline_m     = get_antenna_separation()
    existing_cal   = get_existing_cal()

    wavelength     = C_MS / target_freq_hz
    lambda_half_mm = (wavelength / 2) * 1000

    print()
    print(f"  Signal frequency:  {target_freq_hz/1e6:.3f} MHz")
    print(f"  Wavelength:        {wavelength*1000:.1f} mm")
    print(f"  λ/2:               {lambda_half_mm:.1f} mm")
    print(f"  Your baseline:     {baseline_m*1000:.1f} mm")

    if baseline_m > wavelength / 2 * 1.05:
        print()
        print("  ⚠  WARNING: baseline > λ/2 — phase ambiguity possible.")
        print(f"     Reduce to ≤ {lambda_half_mm:.0f} mm for unambiguous results.")

    print()
    print("  SETUP CHECKLIST before continuing:")
    print("  ──────────────────────────────────")
    print("  [ ] Signal source is ON and transmitting")
    print(f"  [ ] Source is placed at BORESIGHT (directly in front,")
    print(f"      perpendicular to your antenna baseline)")
    print("  [ ] Source is at least 2–3 metres away")
    print("  [ ] Both antennas connected (RX1 and RX2)")
    print("  [ ] Antenna cables are same length")
    print()
    input("  Press Enter when ready to capture...")

    # ── Init hardware ──────────────────────────────────────────────────────
    try:
        sdr, ch0, ch1 = init_bladerf_mimo()
    except Exception as e:
        print(f"\n[ERROR] BladeRF init failed: {e}")
        return

    window = np.blackman(BUFFER_SAMPLES)
    buf    = bytearray(BUFFER_SAMPLES * 8)   # 8 bytes/sample for MIMO

    # ── Tune to target frequency ───────────────────────────────────────────
    ch0.frequency = int(target_freq_hz)
    time.sleep(0.2)   # PLL settle

    print()
    print(f"  Tuned to {target_freq_hz/1e6:.3f} MHz")
    print(f"  Capturing {CAPTURE_FRAMES} frames...")

    # ── Measure phase ─────────────────────────────────────────────────────
    try:
        phase_mean, phase_std, snr, all_phases = measure_phase_at_freq(
            sdr, target_freq_hz, target_freq_hz, window, buf,
            n_frames=CAPTURE_FRAMES, verbose=True
        )
    except Exception as e:
        print(f"\n[ERROR] Capture failed: {e}")
        ch0.enable = False
        ch1.enable = False
        sdr.close()
        return

    # ── Compute bearing with and without existing calibration ─────────────
    bearing_raw, sin_theta_raw = phase_to_bearing(
        phase_mean, target_freq_hz, baseline_m, cal_offset_rad=0.0
    )

    bearing_corrected, sin_theta_cor = phase_to_bearing(
        phase_mean, target_freq_hz, baseline_m, cal_offset_rad=existing_cal
    )

    # ── Compute what offset IS needed to read exactly 0° ──────────────────
    # We want: sin(0°) = 0  →  corrected phase = 0
    # So the required calibration offset = phase_mean itself
    required_cal_rad = phase_mean
    required_cal_deg = math.degrees(required_cal_rad)

    # ── Phase consistency check ───────────────────────────────────────────
    # High std dev = noisy measurement = low confidence
    phase_std_deg     = math.degrees(phase_std)
    confidence        = "HIGH" if phase_std_deg < 15 else \
                        "MEDIUM" if phase_std_deg < 30 else "LOW"

    # ── Results ───────────────────────────────────────────────────────────
    print()
    print("=" * 60)
    print("  CALIBRATION RESULTS")
    print("=" * 60)
    print()
    print(f"  Signal frequency:     {target_freq_hz/1e6:.3f} MHz")
    print(f"  Antenna baseline:     {baseline_m*1000:.1f} mm")
    print(f"  Capture frames:       {CAPTURE_FRAMES}")
    print()
    print(f"  ── Phase Measurement ──────────────────────────────")
    print(f"  Mean Δφ:              {math.degrees(phase_mean):+.3f}°  "
          f"({phase_mean:+.4f} rad)")
    print(f"  Std dev (frame-frame):{phase_std_deg:.2f}°")
    print(f"  Estimated SNR:        {snr:.1f} dB")
    print(f"  Measurement confidence: {confidence}")
    print()

    if snr < 5.0:
        print("  ⚠  LOW SNR — results may be unreliable.")
        print("     Move source closer, increase gain, or check antenna connections.")
        print()

    print(f"  ── Bearing Angles ─────────────────────────────────")
    if bearing_raw is not None:
        print(f"  Raw bearing (no cal):     {bearing_raw:+.2f}°")
    else:
        print(f"  Raw bearing:  INVALID (sin={sin_theta_raw:.3f}, "
              f"check baseline ≤ {lambda_half_mm:.0f}mm)")

    if existing_cal != 0.0:
        if bearing_corrected is not None:
            print(f"  Corrected bearing")
            print(f"    (with existing cal {existing_cal:.4f} rad): {bearing_corrected:+.2f}°")
        else:
            print(f"  Corrected bearing: INVALID")

    print()
    print(f"  ── Calibration Offset ─────────────────────────────")
    print(f"  True bearing of source:   0.00°  (you placed it at boresight)")

    if bearing_raw is not None:
        print(f"  Measured bearing:         {bearing_raw:+.2f}°")
        print(f"  Error:                    {bearing_raw:+.2f}°")
        print()
        print(f"  ┌─────────────────────────────────────────────┐")
        print(f"  │  Set in drone_rf_detector_v3.py:            │")
        print(f"  │                                             │")
        print(f"  │  AOA_PHASE_CAL_RAD = {required_cal_rad:+.4f}              │")
        print(f"  │                    ({required_cal_deg:+.2f}°)             │")
        print(f"  └─────────────────────────────────────────────┘")
    else:
        print()
        print("  Cannot compute calibration offset — bearing was invalid.")
        print("  Check antenna separation is ≤ λ/2.")

    # ── Verification advice ───────────────────────────────────────────────
    print()
    print("  ── Next Steps ─────────────────────────────────────")
    print("  1. Copy the AOA_PHASE_CAL_RAD value above into")
    print("     drone_rf_detector_v3.py")
    print()
    print("  2. VERIFY: move source to known +45° position,")
    print("     run this script again with the new cal value,")
    print("     confirm reading is near +45°.")
    print()
    print("  3. For best accuracy in the detector:")
    print("     - Keep gain at same level used here")
    print("     - Keep antenna orientation consistent")
    print("     - Recalibrate if you change cables or antennas")

    # ── Optional: distribution plot (text histogram) ─────────────────────
    print()
    print("  ── Phase Distribution (frame-by-frame) ────────────")
    phases_deg = [math.degrees(p) for p in all_phases]
    hist_min   = math.floor(min(phases_deg) / 10) * 10
    hist_max   = math.ceil(max(phases_deg) / 10) * 10
    bins       = range(int(hist_min), int(hist_max) + 10, 10)

    counts = {}
    for b in bins:
        counts[b] = sum(1 for p in phases_deg if b <= p < b + 10)

    max_count = max(counts.values()) if counts else 1
    bar_scale = 30 / max_count

    for b in sorted(counts.keys()):
        bar = "█" * int(counts[b] * bar_scale)
        marker = " ← mean" if abs(b - math.degrees(phase_mean)) < 5 else ""
        print(f"  {b:+4d}° to {b+10:+4d}°  {bar:<30} {counts[b]:3d}{marker}")

    print()

    # ── Cleanup ───────────────────────────────────────────────────────────
    ch0.enable = False
    ch1.enable = False
    sdr.close()
    print("  BladeRF closed. Calibration complete.\n")


# ══════════════════════════════════════════════════════════════════════════
#  VERIFICATION MODE — check calibration at a known angle
# ══════════════════════════════════════════════════════════════════════════

def run_verification():
    """
    After calibration: place source at a known angle and verify.
    """
    print("=" * 60)
    print("  AOA CALIBRATION VERIFICATION")
    print("=" * 60)
    print()

    target_freq_hz = get_target_frequency()
    baseline_m     = get_antenna_separation()

    print()
    cal_raw = input("  AOA_PHASE_CAL_RAD to verify: ").strip()
    try:
        cal_rad = float(cal_raw)
    except ValueError:
        print("  Invalid, using 0.0")
        cal_rad = 0.0

    print()
    true_angle_raw = input("  True bearing of source (degrees, +right/-left): ").strip()
    try:
        true_angle = float(true_angle_raw)
    except ValueError:
        true_angle = 0.0

    print()
    print(f"  Expected reading: {true_angle:+.1f}°")
    print(f"  Calibration offset: {cal_rad:.4f} rad ({math.degrees(cal_rad):.2f}°)")
    print()
    input("  Place source at that angle and press Enter...")

    try:
        sdr, ch0, ch1 = init_bladerf_mimo()
    except Exception as e:
        print(f"[ERROR] {e}")
        return

    window = np.blackman(BUFFER_SAMPLES)
    buf    = bytearray(BUFFER_SAMPLES * 8)
    ch0.frequency = int(target_freq_hz)
    time.sleep(0.2)

    phase_mean, phase_std, snr, _ = measure_phase_at_freq(
        sdr, target_freq_hz, target_freq_hz, window, buf,
        n_frames=CAPTURE_FRAMES, verbose=True
    )

    bearing, _ = phase_to_bearing(phase_mean, target_freq_hz, baseline_m, cal_rad)

    print()
    print("  VERIFICATION RESULT")
    print(f"  True bearing:     {true_angle:+.2f}°")
    print(f"  Measured bearing: {bearing:+.2f}°" if bearing is not None else "  Measured: INVALID")
    if bearing is not None:
        error = bearing - true_angle
        print(f"  Error:            {error:+.2f}°")
        if abs(error) < 10:
            print("  ✓ Good calibration")
        elif abs(error) < 20:
            print("  ~ Acceptable for field use")
        else:
            print("  ✗ Re-run boresight calibration")

    ch0.enable = False
    ch1.enable = False
    sdr.close()
    print()


# ══════════════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════════════════

if __name__ == "__main__":
    print()
    print("  1. Boresight calibration  (find AOA_PHASE_CAL_RAD)")
    print("  2. Verification           (confirm at known angle)")
    print()
    choice = input("  Select [1/2]: ").strip()

    if choice == "2":
        run_verification()
    else:
        run_calibration()