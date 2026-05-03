"""
=============================================================================
BLADERF MIMO COHERENCE DIAGNOSTIC
=============================================================================

PURPOSE
--------
Tests whether RX1 and RX2 on your BladeRF 2.0 micro xA4 are truly phase-
coherent — i.e., whether the phase relationship between the two channels
is stable enough to do reliable AoA.

This is the equivalent of the HackRF ZMQ coherence test, but runs natively
against the BladeRF MIMO interface without needing GNURadio or ZMQ.

WHAT IT MEASURES
-----------------
1. PHASE STABILITY TEST
   Injects the same signal into both RX ports (via a single source or
   by using the loopback path) and measures how much the phase difference
   Δφ = angle(RX1 × conj(RX2)) drifts over time.
   
   Result:
     Std dev < 0.05 rad (< 3°):   EXCELLENT — hardware is solid
     Std dev < 0.15 rad (< 9°):   GOOD — AoA usable with averaging
     Std dev < 0.35 rad (< 20°):  MARGINAL — jittery, needs more frames
     Std dev > 0.35 rad (> 20°):  FAIL — something wrong (coupling, cable
                                   length mismatch, loose connector)

2. PHASE DRIFT OVER TIME
   Plots how the phase difference drifts across the capture window.
   A flat line = locked and coherent.
   Slow drift = thermal / PLL settling (usually fine with warmup).
   Fast random variation = coupling or noise floor problem.

3. MUTUAL COUPLING ESTIMATE
   Compares signal power on RX1 vs RX2 when source is present.
   Large imbalance = coupling or gain mismatch between channels.

4. SNR CHECK
   Measures signal-to-noise ratio on both channels.
   AoA accuracy degrades sharply below 10 dB SNR.
   Below 5 dB: phase measurement is essentially noise.

IMPORTANT: ABOUT DIRECT-MOUNT ANTENNAS
-----------------------------------------
If your antennas are plugged directly into the BladeRF SMA ports with no
extension cables, the antenna elements are physically ~20-25mm apart.
λ/2 at 2.4 GHz = 62mm. At 20mm separation you have:

  1. MUTUAL COUPLING: Near-field interaction between antenna elements.
     Creates a direction-dependent, power-dependent phase error.
     Cannot be calibrated out with a single fixed offset.
     This is likely WHY your calibration works sometimes but not always.

  2. REDUCED RESOLUTION: Phase difference scales with d/λ.
     At 20mm: max Δφ = ±(2π × 20/122) = ±1.03 rad
     At 62mm: max Δφ = ±π rad (full range)
     You lose ~60% of angular resolution.

SOLUTION: Use two equal-length SMA pigtail cables (RG316 or RG174),
minimum 100-120mm long, to position antenna elements 60-65mm apart.
Same cable type, same length (within 2mm). This is not optional for
reliable AoA — it is the fundamental physical requirement.

HOW TO RUN
-----------
Mode 1 — LIVE SIGNAL TEST (recommended):
  Use a WiFi source (phone hotspot) placed at boresight.
  Tests real-world phase coherence with actual signal.
  Run this first.

Mode 2 — NOISE FLOOR TEST:
  No signal source needed.
  Measures intrinsic phase noise between the two channels.
  A clean system should show near-random phase (uniform distribution)
  in noise — confirming the channels are independent, not coupled.
  If you see a STABLE phase even in noise, you have coupling.

=============================================================================
"""

import os
import sys
import time
import math
import collections
import numpy as np
from datetime import datetime

sys.path.insert(0, os.getcwd())
os.add_dll_directory(r"C:/Program Files/bladeRF/x64")

from bladerf import _bladerf
import bladerf

# ══════════════════════════════════════════════════════════════════════════
#  CONFIG
# ══════════════════════════════════════════════════════════════════════════

FPGA_IMAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hostedxA4-latest.rbf")
# FPGA_IMAGE      = r"C:/Users/User/CUAS_RF/hostedxA4-latest.rbf"
SAMPLE_RATE     = 20_000_000
FFT_SIZE        = 4096
BUFFER_SAMPLES  = 8192
RX_GAIN_DB      = 25

# Number of frames for the coherence test
N_FRAMES        = 300

# Phase stability thresholds (radians)
THRESH_EXCELLENT = 0.05
THRESH_GOOD      = 0.15
THRESH_MARGINAL  = 0.35

# ══════════════════════════════════════════════════════════════════════════
#  HARDWARE
# ══════════════════════════════════════════════════════════════════════════

def init_mimo():
    sdr = bladerf.BladeRF()
    if not sdr.is_fpga_configured():
        print(f"[INIT] Loading FPGA: {FPGA_IMAGE}")
        sdr.load_fpga(FPGA_IMAGE)
    else:
        print("[INIT] FPGA configured.")

    ch0 = sdr.Channel(bladerf.CHANNEL_RX(0))
    ch1 = sdr.Channel(bladerf.CHANNEL_RX(1))

    for ch in (ch0, ch1):
        ch.sample_rate = SAMPLE_RATE
        ch.bandwidth   = SAMPLE_RATE
        ch.gain        = RX_GAIN_DB

    sdr.sync_config(
        layout         = _bladerf.ChannelLayout.RX_X2,
        fmt            = _bladerf.Format.SC16_Q11,
        num_buffers    = 32,
        buffer_size    = BUFFER_SAMPLES,
        num_transfers  = 16,
        stream_timeout = 5000
    )
    ch0.enable = True
    ch1.enable = True
    return sdr, ch0, ch1


def deinterleave(raw_bytes):
    iq = np.frombuffer(raw_bytes, dtype=np.int16).astype(np.float32) / 2048.0
    return (iq[0::4] + 1j * iq[1::4]), (iq[2::4] + 1j * iq[3::4])


def freq_axis(center_hz):
    return np.linspace(center_hz - SAMPLE_RATE/2,
                       center_hz + SAMPLE_RATE/2,
                       FFT_SIZE, endpoint=False)

# ══════════════════════════════════════════════════════════════════════════
#  CORE MEASUREMENT
# ══════════════════════════════════════════════════════════════════════════

def capture_coherence_data(sdr, center_hz, n_frames, window, buf,
                           target_freq_hz=None):
    """
    Capture n_frames of MIMO data and compute per-frame phase difference.

    If target_freq_hz is given: measures phase at that specific FFT bin.
    If None: uses the broadband cross-correlation (time-domain average).

    Returns dict of per-frame measurements.
    """
    freqs = freq_axis(center_hz)

    if target_freq_hz is not None:
        target_bin = int(np.argmin(np.abs(freqs - target_freq_hz)))
        print(f"  [CAP] Target bin: {target_bin} "
              f"({freqs[target_bin]/1e6:.3f} MHz)")
    else:
        target_bin = None

    phase_history    = []
    power1_history   = []
    power2_history   = []
    snr1_history     = []
    snr2_history     = []

    for i in range(n_frames):
        sdr.sync_rx(buf, BUFFER_SAMPLES)
        s1, s2 = deinterleave(buf)

        n = min(len(s1), len(s2), FFT_SIZE)
        s1w = s1[:n] * window[:n]
        s2w = s2[:n] * window[:n]

        fft1 = np.fft.fftshift(np.fft.fft(s1w, n=FFT_SIZE))
        fft2 = np.fft.fftshift(np.fft.fft(s2w, n=FFT_SIZE))

        if target_bin is not None:
            # Phase at specific frequency bin
            cross = fft1[target_bin] * np.conj(fft2[target_bin])
            phase_history.append(float(np.angle(cross)))

            pwr1 = float(np.abs(fft1[target_bin])**2)
            pwr2 = float(np.abs(fft2[target_bin])**2)

            # Noise estimate: median of bins excluding ±20 around target
            noise_bins = list(range(max(0, target_bin-100), max(0, target_bin-20))) + \
                         list(range(min(FFT_SIZE-1, target_bin+20),
                                    min(FFT_SIZE, target_bin+100)))
            if noise_bins:
                noise1 = float(np.median([np.abs(fft1[b])**2 for b in noise_bins]))
                noise2 = float(np.median([np.abs(fft2[b])**2 for b in noise_bins]))
                snr1_history.append(10 * math.log10(pwr1 / (noise1 + 1e-20) + 1e-12))
                snr2_history.append(10 * math.log10(pwr2 / (noise2 + 1e-20) + 1e-12))

        else:
            # Broadband: time-domain cross-correlation average
            # This uses the raw samples (no FFT), tests overall channel coherence
            avg_cross = np.mean(s1[:n] * np.conj(s2[:n]))
            phase_history.append(float(np.angle(avg_cross)))
            pwr1 = float(np.mean(np.abs(s1[:n])**2))
            pwr2 = float(np.mean(np.abs(s2[:n])**2))

        power1_history.append(10 * math.log10(pwr1 + 1e-20))
        power2_history.append(10 * math.log10(pwr2 + 1e-20))

        if (i + 1) % 50 == 0:
            running_std = float(np.std(phase_history))
            running_mean = float(np.degrees(np.angle(
                np.mean(np.exp(1j * np.array(phase_history)))
            )))
            print(f"  [CAP] Frame {i+1:3d}/{n_frames} — "
                  f"Δφ mean: {running_mean:+.1f}°  "
                  f"std: {math.degrees(running_std):.2f}°")

    return {
        "phase":   np.array(phase_history),
        "power1":  np.array(power1_history),
        "power2":  np.array(power2_history),
        "snr1":    np.array(snr1_history) if snr1_history else None,
        "snr2":    np.array(snr2_history) if snr2_history else None,
        "n":       len(phase_history),
    }

# ══════════════════════════════════════════════════════════════════════════
#  ANALYSIS
# ══════════════════════════════════════════════════════════════════════════

def analyse_coherence(data, label=""):
    """
    Run all diagnostics on captured phase data.
    Returns a dict of results and prints a full report.
    """
    phases   = data["phase"]
    power1   = data["power1"]
    power2   = data["power2"]
    n        = data["n"]

    # ── Circular statistics ───────────────────────────────────────────────
    complex_mean  = np.mean(np.exp(1j * phases))
    phase_mean_rad = float(np.angle(complex_mean))
    phase_mean_deg = math.degrees(phase_mean_rad)

    # Circular std dev (proper angular statistics)
    R = float(np.abs(complex_mean))           # mean resultant length, 0–1
    # Circular std = sqrt(-2 * ln(R))
    if R > 0.999:
        phase_std_rad = 0.0
    else:
        phase_std_rad = float(math.sqrt(-2 * math.log(R + 1e-12)))
    phase_std_deg = math.degrees(phase_std_rad)

    # Linear std (what your HackRF code used — good enough for small spread)
    phase_std_linear = float(np.std(phases))
    phase_std_linear_deg = math.degrees(phase_std_linear)

    # ── Stability classification ──────────────────────────────────────────
    if phase_std_rad < THRESH_EXCELLENT:
        status = "EXCELLENT"
        status_sym = "✓✓"
        aoa_verdict = "AoA ready. Phase is rock-solid."
    elif phase_std_rad < THRESH_GOOD:
        status = "GOOD"
        status_sym = "✓"
        aoa_verdict = "AoA usable. Average 15+ frames per bearing estimate."
    elif phase_std_rad < THRESH_MARGINAL:
        status = "MARGINAL"
        status_sym = "~"
        aoa_verdict = "AoA jittery. Average 50+ frames. Check antenna separation."
    else:
        status = "FAIL"
        status_sym = "✗"
        aoa_verdict = "AoA unreliable. Likely cause: mutual coupling (antennas too close), " \
                      "cable length mismatch, or loose connector."

    # ── Power balance ─────────────────────────────────────────────────────
    mean_pwr1 = float(np.mean(power1))
    mean_pwr2 = float(np.mean(power2))
    power_imbalance_db = abs(mean_pwr1 - mean_pwr2)

    if power_imbalance_db < 1.5:
        power_status = "BALANCED"
    elif power_imbalance_db < 4.0:
        power_status = "SLIGHT IMBALANCE"
    else:
        power_status = "SIGNIFICANT IMBALANCE — gain mismatch or coupling"

    # ── Drift analysis ────────────────────────────────────────────────────
    # Split into 10 windows and measure mean phase per window
    # Drift = how much mean phase changes across windows
    window_size = max(1, n // 10)
    window_means = []
    for w in range(0, n - window_size + 1, window_size):
        chunk  = phases[w:w + window_size]
        w_mean = float(np.angle(np.mean(np.exp(1j * chunk))))
        window_means.append(math.degrees(w_mean))

    if len(window_means) >= 2:
        drift_deg = max(window_means) - min(window_means)
    else:
        drift_deg = 0.0

    if drift_deg < 5:
        drift_status = "STABLE (< 5° drift across capture)"
    elif drift_deg < 15:
        drift_status = f"SLOW DRIFT ({drift_deg:.1f}° — PLL settling, allow longer warmup)"
    else:
        drift_status = f"UNSTABLE ({drift_deg:.1f}° drift — thermal or sync issue)"

    # ── Coupling test ─────────────────────────────────────────────────────
    # In noise (no signal), phase should be RANDOM (circular uniform).
    # If phase is STABLE in noise → channels are coupled → coupling artifact.
    # We detect this via the mean resultant length R.
    # R close to 1 in noise = coupled. R close to 0 in noise = independent (good).
    # (This test is only meaningful in noise-floor mode.)

    # ── Histogram (text) ──────────────────────────────────────────────────
    phases_deg_list = [math.degrees(p) for p in phases]
    hist_min = -180
    hist_max = 180
    bin_width = 20
    bins = range(hist_min, hist_max, bin_width)
    counts = {}
    for b in bins:
        counts[b] = sum(1 for p in phases_deg_list if b <= p < b + bin_width)
    max_count = max(counts.values()) if counts else 1
    bar_scale = 25 / max_count

    # ── Report ────────────────────────────────────────────────────────────
    sep = "═" * 60

    print()
    print(sep)
    if label:
        print(f"  COHERENCE RESULTS — {label}".center(60))
    else:
        print(f"  COHERENCE RESULTS".center(60))
    print(sep)
    print()
    print(f"  Frames captured:      {n}")
    print()
    print(f"  ── Phase Statistics ──────────────────────────────────")
    print(f"  Mean phase (Δφ):      {phase_mean_deg:+.3f}°  "
          f"({phase_mean_rad:+.4f} rad)")
    print(f"  Circular std dev:     {phase_std_deg:.3f}°  "
          f"({phase_std_rad:.4f} rad)")
    print(f"  Linear std dev:       {phase_std_linear_deg:.3f}°  "
          f"({phase_std_linear:.4f} rad)")
    print(f"  Mean resultant R:     {R:.4f}  (1.0=perfect lock, 0=random)")
    print()
    print(f"  ── Status ────────────────────────────────────────────")
    print(f"  [{status_sym}] {status}")
    print(f"      {aoa_verdict}")
    print()
    print(f"  ── Power Balance ─────────────────────────────────────")
    print(f"  RX1 mean power:       {mean_pwr1:.1f} dBFS")
    print(f"  RX2 mean power:       {mean_pwr2:.1f} dBFS")
    print(f"  Imbalance:            {power_imbalance_db:.1f} dB — {power_status}")
    print()
    print(f"  ── Phase Drift ───────────────────────────────────────")
    print(f"  Across-capture drift: {drift_deg:.1f}°")
    print(f"  {drift_status}")
    print()

    if data["snr1"] is not None:
        mean_snr1 = float(np.mean(data["snr1"]))
        mean_snr2 = float(np.mean(data["snr2"]))
        print(f"  ── SNR ───────────────────────────────────────────────")
        print(f"  RX1 SNR:              {mean_snr1:.1f} dB")
        print(f"  RX2 SNR:              {mean_snr2:.1f} dB")
        if min(mean_snr1, mean_snr2) < 5:
            print(f"  ⚠  LOW SNR — AoA phase estimates will be noisy.")
            print(f"     Move source closer or increase RX_GAIN_DB.")
        elif min(mean_snr1, mean_snr2) < 10:
            print(f"  ~  MODERATE SNR — increase averaging frames in detector.")
        else:
            print(f"  ✓  SNR adequate for AoA.")
        print()

    print(f"  ── Phase Distribution ────────────────────────────────")
    for b in sorted(counts.keys()):
        bar    = "█" * int(counts[b] * bar_scale)
        marker = " ← mean" if abs(b - phase_mean_deg) < bin_width else ""
        print(f"  {b:+4d}° to {b+bin_width:+4d}°  {bar:<25} {counts[b]:3d}{marker}")

    print()
    print(f"  ── Interpretation Guide ──────────────────────────────")
    print(f"  Good phase coherence:  histogram is a NARROW spike")
    print(f"  Mutual coupling:       stable phase in noise (R near 1 with no source)")
    print(f"  No coherence:          histogram is nearly FLAT (uniform)")
    print(f"  Phase wrapping:        two spikes 180° apart")
    print()
    print(f"  ── Recommended AOA_FRAMES in detector ────────────────")
    if phase_std_rad < THRESH_EXCELLENT:
        rec_frames = 10
    elif phase_std_rad < THRESH_GOOD:
        rec_frames = 20
    elif phase_std_rad < THRESH_MARGINAL:
        rec_frames = 60
    else:
        rec_frames = "N/A (fix hardware first)"
    print(f"  AOA_FRAMES = {rec_frames}")
    print()
    print(sep)

    return {
        "status":        status,
        "phase_mean_rad": phase_mean_rad,
        "phase_std_rad":  phase_std_rad,
        "R":              R,
        "drift_deg":      drift_deg,
        "power_imbalance_db": power_imbalance_db,
        "recommended_frames": rec_frames,
    }


# ══════════════════════════════════════════════════════════════════════════
#  TEST MODES
# ══════════════════════════════════════════════════════════════════════════

WIFI_CHANNELS = {
    1: 2_412e6, 2: 2_417e6, 3: 2_422e6, 4: 2_427e6,
    5: 2_432e6, 6: 2_437e6, 7: 2_442e6, 8: 2_447e6,
    9: 2_452e6, 10: 2_457e6, 11: 2_462e6, 12: 2_467e6, 13: 2_472e6,
}

def parse_freq(raw):
    val = float(raw)
    if 1 <= val <= 13 and val == int(val):
        return WIFI_CHANNELS[int(val)]
    elif 2400 <= val <= 2500:
        return val * 1e6
    elif 2.4 <= val <= 2.5:
        return val * 1e9
    raise ValueError(f"Unrecognised frequency: {raw}")


def test_live_signal(sdr, ch0):
    """Test coherence with a real signal source present."""
    print()
    print("  LIVE SIGNAL TEST")
    print("  ─────────────────────────────────────────────────────")
    print("  Requires: signal source ON and transmitting.")
    print()
    print("  Enter your signal frequency:")
    print("  (WiFi channel 1-13, MHz e.g. 2437, or GHz e.g. 2.437)")
    print()

    while True:
        raw = input("  Frequency / Channel: ").strip()
        try:
            freq_hz = parse_freq(raw)
            print(f"  → {freq_hz/1e6:.3f} MHz")
            break
        except Exception:
            print("  ! Try again (e.g.: 6  or  2437  or  2.437)")

    ch0.frequency = int(freq_hz)
    time.sleep(0.25)

    window = np.blackman(BUFFER_SAMPLES)
    buf    = bytearray(BUFFER_SAMPLES * 8)

    print()
    print(f"  Capturing {N_FRAMES} frames with live signal...")
    data = capture_coherence_data(sdr, freq_hz, N_FRAMES, window, buf,
                                  target_freq_hz=freq_hz)
    return analyse_coherence(data, label=f"LIVE SIGNAL @ {freq_hz/1e6:.1f} MHz")


def test_noise_floor(sdr, ch0):
    """
    Test coherence at noise floor (no signal).
    Detects mutual coupling between antennas.

    In a healthy uncoupled system: phases should be RANDOM → R near 0.
    If phases are STABLE in noise → antennas are coupled → R near 1.
    """
    print()
    print("  NOISE FLOOR / COUPLING TEST")
    print("  ─────────────────────────────────────────────────────")
    print("  No signal source needed.")
    print("  Tests whether antennas are mutually coupled.")
    print()
    print("  Turn off or remove any nearby signal sources.")
    print("  (WiFi is okay — we tune to an empty channel)")
    print()

    # Tune to a typically empty frequency between WiFi channels
    test_freq = 2_419_000_000   # between ch1 and ch2 — usually empty
    ch0.frequency = test_freq
    time.sleep(0.25)

    window = np.blackman(BUFFER_SAMPLES)
    buf    = bytearray(BUFFER_SAMPLES * 8)

    print(f"  Tuned to {test_freq/1e6:.1f} MHz (between WiFi ch1 and ch2).")
    print(f"  Capturing {N_FRAMES} frames at noise floor...")
    print()

    data = capture_coherence_data(sdr, test_freq, N_FRAMES, window, buf,
                                  target_freq_hz=None)  # broadband, no target bin
    result = analyse_coherence(data, label="NOISE FLOOR / COUPLING TEST")

    # Additional coupling interpretation
    R = result["R"]
    print(f"  ── Coupling Interpretation ───────────────────────────")
    print(f"  R = {R:.4f}")
    print()
    if R < 0.15:
        print("  ✓ GOOD: R is near 0 in noise.")
        print("    Channels are independent. No significant mutual coupling.")
        print("    This is the expected result for antennas ≥ λ/2 apart.")
    elif R < 0.40:
        print("  ~ MODERATE COUPLING DETECTED: R is elevated.")
        print("    Antennas are partially coupled. This creates a direction-")
        print("    dependent phase error that degrades AoA accuracy.")
        print("    Recommendation: increase antenna separation.")
    else:
        print("  ✗ STRONG COUPLING DETECTED: R is high in noise.")
        print("    This is the primary reason your calibration is inconsistent.")
        print("    The coupling creates a phase bias that changes with signal")
        print("    direction and strength — it cannot be fixed with a single")
        print("    calibration offset.")
        print()
        print("    ROOT CAUSE: Antennas are too close (< λ/2 = 62mm).")
        print("    FIX: Use two equal-length SMA pigtail cables (≥ 100mm each)")
        print("         to physically separate the antenna elements to 62mm.")
    print()

    return result


def compare_with_without_source(sdr, ch0):
    """
    Advanced: capture noise floor first, then live signal.
    Compare R values — shows how much of the coherence is signal vs coupling.
    """
    print()
    print("  FULL COHERENCE COMPARISON (noise → signal)")
    print("  ─────────────────────────────────────────────────────")
    print()

    # Step 1: noise floor
    print("  STEP 1: Noise floor measurement.")
    print("  Make sure NO signal source is present or pointed at antennas.")
    input("  Press Enter to capture noise floor...")

    test_freq = 2_419_000_000
    ch0.frequency = test_freq
    time.sleep(0.2)
    window = np.blackman(BUFFER_SAMPLES)
    buf    = bytearray(BUFFER_SAMPLES * 8)

    data_noise = capture_coherence_data(sdr, test_freq, N_FRAMES, window, buf,
                                        target_freq_hz=None)
    res_noise  = analyse_coherence(data_noise, label="NOISE FLOOR")

    # Step 2: live signal
    print()
    print("  STEP 2: Live signal measurement.")
    print("  Power on your signal source and place at boresight.")
    raw_freq = input("  Signal frequency: ").strip()
    try:
        sig_freq = parse_freq(raw_freq)
    except Exception:
        sig_freq = 2_437_000_000
        print(f"  Using default: {sig_freq/1e6:.1f} MHz")

    input("  Press Enter to capture live signal...")
    ch0.frequency = int(sig_freq)
    time.sleep(0.2)

    data_sig = capture_coherence_data(sdr, sig_freq, N_FRAMES, window, buf,
                                      target_freq_hz=sig_freq)
    res_sig  = analyse_coherence(data_sig, label="LIVE SIGNAL")

    # Comparison summary
    print()
    print("  ══ COMPARISON SUMMARY ══════════════════════════════════")
    print(f"  Noise floor R:  {res_noise['R']:.4f}  std: "
          f"{math.degrees(res_noise['phase_std_rad']):.2f}°")
    print(f"  Live signal R:  {res_sig['R']:.4f}  std: "
          f"{math.degrees(res_sig['phase_std_rad']):.2f}°")
    print()

    r_noise  = res_noise["R"]
    r_signal = res_sig["R"]
    r_gain   = r_signal - r_noise

    print(f"  Signal-to-coupling gain in R: {r_gain:+.4f}")
    print()

    if r_noise > 0.30 and r_gain < 0.30:
        print("  ✗ DIAGNOSIS: High coupling, signal barely improves coherence.")
        print("    Your AoA readings are dominated by coupling artifact.")
        print("    The 'phase' you're measuring is mostly from antenna coupling,")
        print("    not from the signal's direction of arrival.")
        print("    → Separate your antennas to ≥ 62mm immediately.")
    elif r_noise < 0.15 and r_signal > 0.70:
        print("  ✓ DIAGNOSIS: Excellent. Low coupling, strong signal coherence.")
        print("    Hardware is suitable for AoA. Proceed with calibration.")
    elif r_noise < 0.30 and r_signal > 0.50:
        print("  ~ DIAGNOSIS: Acceptable. Some coupling but signal dominates.")
        print("    AoA will work with sufficient averaging.")
    else:
        print("  ~ DIAGNOSIS: Mixed. Increase antenna separation for best results.")
    print()


# ══════════════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════════════════

def main():
    print()
    print("╔" + "═"*58 + "╗")
    print("║   BLADERF MIMO COHERENCE DIAGNOSTIC                    ║")
    print("║   BladeRF 2.0 micro xA4                                ║")
    print("╚" + "═"*58 + "╝")
    print()
    print("  Select test:")
    print()
    print("  1. Live signal coherence test")
    print("     (source ON, placed at boresight)")
    print()
    print("  2. Noise floor / mutual coupling test")
    print("     (no source needed — detects antenna coupling)")
    print()
    print("  3. Full comparison: noise → signal")
    print("     (most informative — runs both in sequence)")
    print()

    choice = input("  Select [1/2/3]: ").strip()

    try:
        sdr, ch0, ch1 = init_mimo()
    except Exception as e:
        print(f"\n[ERROR] BladeRF init failed: {e}")
        return

    try:
        if choice == "2":
            test_noise_floor(sdr, ch0)
        elif choice == "3":
            compare_with_without_source(sdr, ch0)
        else:
            test_live_signal(sdr, ch0)

    except KeyboardInterrupt:
        print("\n[STOP] Interrupted.")
    finally:
        ch0.enable = False
        ch1.enable = False
        sdr.close()
        print("[DONE] BladeRF closed.\n")


if __name__ == "__main__":
    main()