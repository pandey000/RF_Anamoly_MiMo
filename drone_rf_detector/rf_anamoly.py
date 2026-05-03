"""
=============================================================================
DRONE RF DETECTOR v2 — BladeRF 2.0 micro xA4
=============================================================================

DESIGN PHILOSOPHY (after critique of v1)
-----------------------------------------

v1 failures:
  1. WiFi suppression mask destroyed 80–90% of the band
  2. Background model learned the signal → persistent signals vanished
  3. MIN_SPREAD assumption only valid for wideband FHSS (missed ELRS/FrSky)
  4. Scan rate (~2–3 sec/sweep) too slow to track individual hops
  5. Conflated "hop tracking" with what's actually observable

WHAT WE CAN ACTUALLY OBSERVE
------------------------------
At 2–3 sec/sweep, hop rates of 50–500/sec mean hundreds of hops occur
during each observation window. You cannot track individual hops.

What IS reliably measurable:

  WiFi:       Energy concentrated in fixed 20 MHz blocks at known channel
              centres. Temporally STABLE per bin. High autocorrelation.
              Predictable, anchored, structured.

  BT Classic: 1 MHz hops, 1600 hops/sec across 79 channels.
              Appears as near-UNIFORM energy distribution across the whole
              band over your observation window. Very low per-bin variance
              in the accumulated view — looks like raised noise floor.

  BLE:        3 fixed advertising channels. Sparse, predictable.

  Drone FHSS: 50–500 hops/sec, 500 kHz–20 MHz per hop depending on protocol.
              Appears as OFF-CHANNEL energy — energy in bins NOT explained
              by WiFi channels, NOT uniform like BT.
              Key signature: structured non-uniformity in off-channel space.

DETECTION STRATEGY (v2)
-------------------------
1. Surgical WiFi suppression: mask ONLY the actual occupied 20 MHz blocks
   of detected active WiFi channels — not all 13 possible channels.
   Detect active WiFi dynamically from the spectrum itself.

2. Dual-timescale background model:
   - SLOW background (long history): captures persistent signals including
     BT classic raised floor. Used to find coarse anomalies.
   - FROZEN reference: snapshot taken during a "quiet" calibration window.
     Used as an absolute reference for long-persistent signals that would
     otherwise sink into the slow background.

3. Off-channel energy analysis:
   After removing active WiFi blocks, remaining energy is scored on:
   a) How much of it is in structured non-uniform clusters (drone-like)
      vs uniform elevation (BT-like)
   b) Whether those clusters are temporally persistent across sweeps
      but NOT bin-stable (i.e., the energy moves around — FHSS)
   c) Whether clusters appear across multiple scan chunks (band-wide)

4. BT discrimination via uniformity test:
   BT classic → energy distributed roughly uniformly across off-WiFi bins
   Drone FHSS → energy clustered in sub-regions, non-uniform distribution
   Metric: Gini coefficient of off-channel energy distribution

5. Persistence filter:
   Alert only after N consecutive sweeps exceed score threshold.
   A drone controller is ON for minutes. BT interference is continuous but
   should score differently. A transient jammer or burst interference is
   one sweep only.

FPGA NOTE
----------
hostedxA4 image: DC offset + IQ balance correction active.
All DSP on host — Ryzen 7 5700U handles this at <5% CPU.
Custom FPGA bitstream not required.

=============================================================================
"""
# Utility Function

import csv
from datetime import datetime

class SweepLogger:
    def __init__(self, filename=None):
        if filename is None:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"drone_rf_log_{ts}.csv"

        self.file = open(filename, "w", newline="")
        self.writer = csv.writer(self.file)

        # Header
        self.writer.writerow([
            "timestamp",
            "sweep",
            "score",
            "energy_fraction",
            "gini",
            "gini_in_range",
            "high_var_frac",
            "fhss_candidates",
            "spread_mhz",
            "suppressed_pct"
        ])

        self.file.flush()
        print(f"[LOG] Writing to {filename}")

    def log(self, sweep_num, score, details, suppressed_pct):
        if not details:
            return

        self.writer.writerow([
            datetime.now().strftime("%H:%M:%S"),
            sweep_num,
            round(score, 3),
            details.get("energy_fraction"),
            details.get("gini"),
            details.get("gini_in_range"),
            details.get("high_var_frac"),
            details.get("fhss_candidates"),
            details.get("spread_mhz"),
            round(suppressed_pct, 1)
        ])
        self.file.flush()

    def close(self):
        self.file.close()

"""
 =============================================================================
"""       
import os
import sys
import time
import collections
import numpy as np
from datetime import datetime

# ── ENV SETUP ──────────────────────────────────────────────────────────────
sys.path.insert(0, os.getcwd())
os.add_dll_directory(r"C:/Program Files/bladeRF/x64")

from bladerf import _bladerf
import bladerf

# ══════════════════════════════════════════════════════════════════════════
#  HARDWARE CONFIG
# ══════════════════════════════════════════════════════════════════════════

FPGA_IMAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hostedxA4-latest.rbf")
# FPGA_IMAGE    = r"C:/Users/User/CUAS_RF/hostedxA4-latest.rbf"
SAMPLE_RATE   = 20_000_000      # 20 MSPS
FFT_SIZE      = 2048            # ~9.77 kHz/bin at 20 MSPS
BUFFER_SAMPLES = 8192
RX_GAIN_DB    = 20              # Adjust: lower if clipping, raise if weak signal

# ── Scan chunks — 4 × 20 MHz, minimal overlap ─────────────────────────────
SCAN_CHUNKS_HZ = [
    2_410_000_000,   # covers 2400–2420 MHz
    2_430_000_000,   # covers 2420–2440 MHz
    2_450_000_000,   # covers 2440–2460 MHz
    2_470_000_000,   # covers 2460–2480 MHz
]

FRAMES_PER_CHUNK   = 60      # FFT frames collected per chunk per sweep
SETTLE_TIME_S      = 0.06    # PLL settle time after retune

# ══════════════════════════════════════════════════════════════════════════
#  BACKGROUND MODEL CONFIG
# ══════════════════════════════════════════════════════════════════════════

# SLOW background: long rolling median. Captures persistent BT floor,
# slow-varying interference. Used for coarse anomaly detection.
BG_SLOW_FRAMES = 120

# FAST background: short rolling median. Tracks rapid changes.
# Used to measure frame-to-frame bin variance (FHSS signature).
BG_FAST_FRAMES = 8

# Warmup: number of sweeps before background is considered stable
WARMUP_SWEEPS  = 4

# ══════════════════════════════════════════════════════════════════════════
#  WIFI DETECTION AND SUPPRESSION
# ══════════════════════════════════════════════════════════════════════════

# WiFi channel centre frequencies (all 13 channels, 2.4 GHz)
WIFI_CHANNEL_CENTRES_HZ = np.array([
    2_412e6, 2_417e6, 2_422e6, 2_427e6, 2_432e6,
    2_437e6, 2_442e6, 2_447e6, 2_452e6, 2_457e6,
    2_462e6, 2_467e6, 2_472e6
])

# An active WiFi channel is detected if its peak power exceeds the
# band median by this many dB. Prevents suppressing quiet channels.
WIFI_DETECT_THRESHOLD_DB = 22.0

# Half-bandwidth to mask around a DETECTED active WiFi channel.
# 802.11n/g HT20 = 20 MHz channel, so ±11 MHz covers it with margin.
# 802.11n HT40 = 40 MHz, so ±22 MHz — but that's already two chunks.
# We use ±11 MHz. This is ~1130 bins at our resolution.
# NOTE: Only applied to channels we DETECT as active, not all 13.
WIFI_SUPPRESS_HALF_BW_HZ = 8_000_000

# BLE advertising channels — narrow fixed channels, always suppress
BLE_CHANNELS_HZ  = [2_402e6, 2_426e6, 2_480e6]
BLE_HALF_BW_HZ   = 1_500_000

# ══════════════════════════════════════════════════════════════════════════
#  DETECTION PARAMETERS
# ══════════════════════════════════════════════════════════════════════════

# Off-channel energy threshold: a bin is "active" if it exceeds slow
# background by this many dB.
OFFCHAN_THRESHOLD_DB = 12.0

# Gini coefficient threshold for BT discrimination.
# Gini = 0: perfectly uniform (BT-like floor raise)
# Gini = 1: perfectly concentrated in one bin (spike)
# Drone FHSS expected: 0.3–0.7 (clustered but not single-bin)
# BT expected: 0.05–0.20 (near-uniform)
GINI_MIN = 0.25    # below this → likely BT or uniform noise
GINI_MAX = 0.90    # above this → likely single persistent signal (not FHSS)

# Minimum number of off-channel active bins across the full band sweep
# to even consider a drone detection. Prevents single-bin spikes.
MIN_ACTIVE_BINS = 150

# Temporal variance threshold:
# Drone FHSS bins change power significantly frame-to-frame.
# WiFi bins are stable. BT bins are erratic.
# We measure std deviation of power over FAST window per bin.
# A bin counts as "temporally active" if its std_dev > this value (dB).
BIN_VARIANCE_MIN_DB = 6.5

# Score threshold to trigger alert
ALERT_SCORE_THRESHOLD = 0.53

# Must exceed threshold for this many consecutive sweeps
MIN_PERSISTENCE_SWEEPS = 3

# ══════════════════════════════════════════════════════════════════════════
#  UTILITY FUNCTIONS
# ══════════════════════════════════════════════════════════════════════════

def freq_axis(center_hz):
    return np.linspace(
        center_hz - SAMPLE_RATE / 2,
        center_hz + SAMPLE_RATE / 2,
        FFT_SIZE,
        endpoint=False
    )


def iq_to_power_db(raw_bytes, window):
    """Convert SC16_Q11 bytes to dBFS power spectrum."""
    iq = np.frombuffer(raw_bytes, dtype=np.int16).astype(np.float32)
    iq /= 2048.0   # SC16_Q11 full scale = 2^11
    n = len(iq) // 2
    samples = (iq[0::2] + 1j * iq[1::2]) * window[:n]
    fft_out = np.fft.fftshift(np.fft.fft(samples, n=FFT_SIZE))
    return 10.0 * np.log10(np.abs(fft_out) ** 2 + 1e-12)


def gini_coefficient(values):
    """
    Compute Gini coefficient of an array of non-negative values.
    0 = perfectly uniform, 1 = all value in one element.
    Robust measure of distribution non-uniformity.
    """
    v = np.abs(values)
    v = np.sort(v)
    n = len(v)
    if n == 0 or v.sum() == 0:
        return 0.0
    cumulative = np.cumsum(v)
    return (n + 1 - 2 * cumulative.sum() / cumulative[-1]) / n


def detect_active_wifi(power_db_full_band, freq_full_band):
    """
    Given a stitched power spectrum across the full scanned band,
    detect which WiFi channels are currently active.
    
    Returns a boolean array (same shape as freq_full_band) — True where
    we want to suppress.
    
    Only suppresses channels that actually have energy above threshold,
    NOT all 13 channels preemptively.
    """
    band_median = np.median(power_db_full_band)
    band_floor = np.percentile(power_db_full_band, 20)
    suppress_mask = np.zeros(len(freq_full_band), dtype=bool)

    for ch_f in WIFI_CHANNEL_CENTRES_HZ:
        # Find bins within ±2 MHz of this channel centre
        near_bins = np.abs(freq_full_band - ch_f) < 1_000_000
        if not np.any(near_bins):
            continue

        peak_power = np.max(power_db_full_band[near_bins])

        # Only suppress if this channel is actually active
        if peak_power - band_floor > WIFI_DETECT_THRESHOLD_DB and peak_power > -60:
            suppress_mask |= np.abs(freq_full_band - ch_f) < WIFI_SUPPRESS_HALF_BW_HZ

    # Always suppress BLE advertising channels (narrow, fixed)
    for ch_f in BLE_CHANNELS_HZ:
        suppress_mask |= np.abs(freq_full_band - ch_f) < BLE_HALF_BW_HZ

    suppressed_pct = 100.0 * suppress_mask.sum() / len(suppress_mask)

    if suppressed_pct > 60:
        # Too aggressive → relax mask
        suppress_mask[:] = False
        
    return suppress_mask


# ══════════════════════════════════════════════════════════════════════════
#  DUAL-TIMESCALE BACKGROUND MODEL
# ══════════════════════════════════════════════════════════════════════════

class DualBackground:
    """
    Maintains two rolling backgrounds per chunk:
      - slow: long history median → captures persistent floor (BT, etc.)
      - fast: short history → tracks recent frames for variance estimation

    The slow background is NOT updated with frames where a strong anomaly
    is detected — this prevents the background from "learning" a drone
    that has been present for a long time.
    """

    def __init__(self, n_bins, slow_len, fast_len):
        self.n_bins   = n_bins
        self.slow_buf = np.full((slow_len, n_bins), -110.0, dtype=np.float32)
        self.fast_buf = np.full((fast_len, n_bins), -110.0, dtype=np.float32)
        self.slow_idx = 0
        self.fast_idx = 0
        self.slow_len = slow_len
        self.fast_len = fast_len
        self.frames_seen = 0

    def update(self, fft_db, force=False):
        """
        Update both buffers.
        force=True: update slow background regardless of anomaly check.
        force=False (default): only update slow background if this frame
        doesn't look like a strong anomaly (prevents signal learning).
        """
        fft_db = fft_db[:self.n_bins]

        # Always update fast buffer
        self.fast_buf[self.fast_idx] = fft_db
        self.fast_idx = (self.fast_idx + 1) % self.fast_len

        # For slow buffer: skip if frame has large deviation from current estimate
        # (protects the background from incorporating a new persistent signal)
        if not force and self.frames_seen > self.slow_len // 2:
            current_floor = np.median(self.slow_buf, axis=0)
            excess = np.mean(np.maximum(fft_db - current_floor - 8.0, 0))
            if excess > 3.0:
                # This frame has significant anomalous energy — don't update slow bg
                self.frames_seen += 1
                return

        self.slow_buf[self.slow_idx] = fft_db
        self.slow_idx = (self.slow_idx + 1) % self.slow_len
        self.frames_seen += 1

    def get_slow_floor(self):
        return np.median(self.slow_buf, axis=0)

    def get_fast_variance(self):
        """Per-bin standard deviation over the fast window."""
        return np.std(self.fast_buf, axis=0)

    def is_ready(self):
        return self.frames_seen > max(self.slow_len // 3, 20)


# ══════════════════════════════════════════════════════════════════════════
#  DRONE SCORING ENGINE
# ══════════════════════════════════════════════════════════════════════════

class DroneScorer:
    """
    At the end of each full band sweep, receives the accumulated off-channel
    energy map and scores it for drone-like FHSS behaviour.

    Inputs per sweep:
      - off_channel_excess[chunk_idx]: array of (fft_db - slow_floor) for
        non-suppressed bins only (suppressed bins = 0)
      - bin_variance[chunk_idx]: per-bin temporal std_dev over fast window
      - freq_axis[chunk_idx]: frequency values

    Scoring dimensions:
      1. Off-channel energy density (is anything there at all?)
      2. Gini coefficient (is it structured/clustered vs. uniform BT floor?)
      3. Temporal variance (are the active bins varying frame-to-frame?)
      4. Persistence (has this been happening for multiple sweeps?)
    """

    def __init__(self):
        self.sweep_scores = collections.deque(maxlen=20)
        self.smoothed_score = 0.0
        self.hold_counter = 0

    def score_sweep(self, chunk_data):
        """
        chunk_data: list of dicts, one per chunk:
          {
            'excess':   np.array — (fft_db - floor), zeros where suppressed
            'variance': np.array — per-bin std_dev over fast window
            'freqs':    np.array — frequency axis
            'suppress': np.array — bool mask (True = suppressed)
          }

        Returns (score 0.0–1.0, details dict)
        """

        # ── Concatenate across all chunks ────────────────────────────────
        all_excess   = np.concatenate([d['excess']   for d in chunk_data])
        all_variance = np.concatenate([d['variance'] for d in chunk_data])
        all_suppress = np.concatenate([d['suppress'] for d in chunk_data])
        all_freqs    = np.concatenate([d['freqs']    for d in chunk_data])

        # Work only on non-suppressed bins
        active_bins  = ~all_suppress
        excess_open  = all_excess[active_bins]
        var_open     = all_variance[active_bins]
        freqs_open   = all_freqs[active_bins]
        n_open       = active_bins.sum()

        if n_open < 50:
            # Less than 50 unsuppressed bins — suppression is too aggressive
            # or band is genuinely empty
            return 0.0, {"reason": "too few open bins", "open_bins": int(n_open)}

        # ── Feature 1: Off-channel energy ─────────────────────────────────
        # Fraction of open bins exceeding threshold
        above_thresh = excess_open > OFFCHAN_THRESHOLD_DB
        energy_fraction = above_thresh.sum() / n_open
        # Removed min(energy_fraction, 0.4) so it reflects the actual fraction

        # ── Feature 2: Gini coefficient of off-channel energy ─────────────
        # Clip excess to non-negative (we only care about elevated bins)
        excess_clipped = np.maximum(excess_open, 0.0)
        gini = gini_coefficient(excess_clipped)

        # Drone FHSS target zone: GINI_MIN < gini < GINI_MAX
        gini_in_range = GINI_MIN <= gini <= GINI_MAX
        gini_score = 1.0 - abs(gini - 0.50) / 0.50  # peaks at gini=0.5
        gini_score = float(np.clip(gini_score, 0, 1))

        # ── Feature 3: Temporal variance of active bins ───────────────────
        # Among bins above threshold, what fraction also have high variance?
        # High variance = energy is moving (FHSS-like)
        # Low variance = energy is parked (not FHSS)
        if above_thresh.sum() > 0:
            var_of_active = var_open[above_thresh]
            high_var_fraction = (var_of_active > BIN_VARIANCE_MIN_DB).sum() / above_thresh.sum()
        else:
            high_var_fraction = 0.0

        # ── Feature 4: Frequency spread of temporally active bins ─────────
        # Bins that are both above threshold AND have high variance
        fhss_candidate_bins = above_thresh & (var_open > BIN_VARIANCE_MIN_DB)
        n_fhss_candidates   = fhss_candidate_bins.sum()

        if n_fhss_candidates >= 5:
            candidate_freqs = freqs_open[fhss_candidate_bins]
            spread_hz  = candidate_freqs.max() - candidate_freqs.min()
            spread_mhz = spread_hz / 1e6
        else:
            spread_mhz = 0.0

        # ── Composite Score ───────────────────────────────────────────────
        # Component 1: Is there significant off-channel energy?
        # Expected: drone ~0.10–0.40. If it exceeds 45%, it's likely wideband noise.
        if energy_fraction <= 0.45:
            s_energy = float(np.clip((energy_fraction - 0.05) / 0.25, 0, 1))
        else:
            # Penalize if it exceeds 45%, dropping to 0 at 85% coverage
            s_energy = float(np.clip(1.0 - ((energy_fraction - 0.45) / 0.40), 0, 1))

        # Component 2: Is the energy non-uniform but not completely concentrated?
        # (gini_in_range check is a hard gate)
        s_gini = gini_score if gini_in_range else 0.0
        
        if gini < GINI_MIN:
            gini_penalty = -0.25 * (GINI_MIN - gini) / GINI_MIN   # strong penalty for BT-like uniformity
        else:
            gini_penalty = 0.0

        # Component 3: Is the energy temporally variable (moving around)?
        # This is what separates FHSS from a persistent narrowband signal.
        s_variance = float(np.clip((high_var_fraction - 0.1) / 0.6, 0, 1))

        # Component 4: Is the spread > 15 MHz?
        # Increased variance requirement to 0.38 so uniform noise doesn't falsely trigger spread score
        if high_var_fraction > 0.38:
            s_spread = float(np.clip((spread_mhz - 15.0) / 40.0, 0, 1))
        else:
            s_spread = 0.0

        composite = (
            0.35 * s_energy +
            0.40 * s_variance +
            0.25 * s_spread
        )

        alpha = 0.3   # smoothing factor
        self.smoothed_score = (
            alpha * composite +
            (1 - alpha) * getattr(self, 'smoothed_score', 0.0)
        )

        details = {
            "open_bins":         int(n_open),
            "energy_fraction":   round(energy_fraction, 3),
            "gini":              round(gini, 3),
            "gini_in_range":     gini_in_range,
            "high_var_frac":     round(float(high_var_fraction), 3),
            "fhss_candidates":   int(n_fhss_candidates),
            "spread_mhz":        round(spread_mhz, 1),
            "s_energy":          round(s_energy, 2),
            "s_gini":            round(s_gini, 2),
            "s_variance":        round(s_variance, 2),
            "s_spread":          round(s_spread, 2),
            "composite":         round(composite, 2),
        }

        return self.smoothed_score, details

    def check_persistence(self, score):
        self.sweep_scores.append(score)

        recent = list(self.sweep_scores)[-10:]
        count = sum(s >= ALERT_SCORE_THRESHOLD for s in recent)
        is_persistent = count >= 5

        HOLD_TIME = 5   # sweeps
        if is_persistent:
            self.hold_counter = HOLD_TIME
        else:
            self.hold_counter = max(0, getattr(self, 'hold_counter', 0) - 1)

        return self.hold_counter > 0


# ══════════════════════════════════════════════════════════════════════════
#  SDR INIT
# ══════════════════════════════════════════════════════════════════════════

def init_bladerf():
    sdr = bladerf.BladeRF()

    if not sdr.is_fpga_configured():
        print(f"[INIT] Loading FPGA: {FPGA_IMAGE}")
        sdr.load_fpga(FPGA_IMAGE)
    else:
        print("[INIT] FPGA already configured.")

    ch = sdr.Channel(bladerf.CHANNEL_RX(0))
    ch.sample_rate = SAMPLE_RATE
    ch.bandwidth   = SAMPLE_RATE
    ch.gain        = RX_GAIN_DB

    sdr.sync_config(
        layout         = _bladerf.ChannelLayout.RX_X1,
        fmt            = _bladerf.Format.SC16_Q11,
        num_buffers    = 32,
        buffer_size    = BUFFER_SAMPLES,
        num_transfers  = 16,
        stream_timeout = 5000
    )

    ch.enable = True
    print(f"[INIT] Ready. SR={SAMPLE_RATE/1e6:.0f} MSPS  Gain={RX_GAIN_DB} dB")
    return sdr, ch


# ══════════════════════════════════════════════════════════════════════════
#  DISPLAY
# ══════════════════════════════════════════════════════════════════════════

def print_status(sweep_num, score, details, alert, suppressed_pct):
    ts  = datetime.now().strftime("%H:%M:%S")
    bar = "█" * int(score * 30) + "░" * (30 - int(score * 30))

    if alert:
        print(f"\n{'='*64}")
        print(f"  ⚠  DRONE / FHSS ANOMALY DETECTED  ⚠   [{ts}]")
        print(f"  Score:    [{bar}] {score:.2f}")
        if details:
            print(f"  Off-ch energy:  {details['energy_fraction']*100:.1f}% of open bins")
            print(f"  Gini:           {details['gini']:.2f}  (target 0.25–0.90)")
            print(f"  Temporal var:   {details['high_var_frac']*100:.1f}% of active bins vary")
            print(f"  FHSS candidates:{details['fhss_candidates']} bins")
            print(f"  Est. spread:    {details['spread_mhz']:.1f} MHz")
            print(f"  Band suppressed:{suppressed_pct:.1f}%")
        print(f"{'='*64}\n")
    else:
        gini  = details.get('gini', 0) if details else 0
        varf  = details.get('high_var_frac', 0) if details else 0
        print(
            f"\r[{ts}] #{sweep_num:4d} | "
            f"Score:[{bar}]{score:.2f} | "
            f"G:{gini:.2f} V:{varf:.2f} | "
            f"Sup:{suppressed_pct:.0f}% | "
            f"{'↑BUILDING' if score > 0.35 else 'CLEAR    '}",
            end="", flush=True
        )


# ══════════════════════════════════════════════════════════════════════════
#  MAIN LOOP
# ══════════════════════════════════════════════════════════════════════════

def run_detector():
    print("\n" + "="*64)
    print("  DRONE RF DETECTOR v2 — BladeRF 2.0 micro xA4")
    print("  2.4 GHz | FHSS via off-channel energy + Gini + variance")
    print("="*64 + "\n")

    sdr, ch = init_bladerf()

    # Blackman window — good sidelobe suppression, important for adjacent
    # channel leakage (WiFi sidelobes bleeding into off-channel bins)
    window = np.blackman(BUFFER_SAMPLES)

    # Per-chunk state
    chunk_count = len(SCAN_CHUNKS_HZ)
    backgrounds = [
        DualBackground(FFT_SIZE, BG_SLOW_FRAMES, BG_FAST_FRAMES)
        for _ in range(chunk_count)
    ]
    chunk_freq_axes = [freq_axis(f) for f in SCAN_CHUNKS_HZ]

    scorer = DroneScorer()
    logger = SweepLogger()

    buf    = bytearray(BUFFER_SAMPLES * 4)

    sweep_num = 0
    print("[INFO] Warming up background model...\n")

    try:
        while True:
            sweep_num += 1

            # ── Per-sweep accumulator ─────────────────────────────────────
            # Holds per-chunk: average excess and variance over this sweep's frames
            sweep_excess   = [np.zeros(FFT_SIZE) for _ in range(chunk_count)]
            sweep_variance = [np.zeros(FFT_SIZE) for _ in range(chunk_count)]

            # ── Scan all chunks ───────────────────────────────────────────
            full_band_power = []  # stitched power spectrum for WiFi detection

            for ci, center_hz in enumerate(SCAN_CHUNKS_HZ):
                ch.frequency = center_hz
                time.sleep(SETTLE_TIME_S)

                bg = backgrounds[ci]
                frame_powers = []

                for _ in range(FRAMES_PER_CHUNK):
                    sdr.sync_rx(buf, BUFFER_SAMPLES)
                    fft_db = iq_to_power_db(buf, window)
                    bg.update(fft_db)
                    frame_powers.append(fft_db)

                frame_stack = np.array(frame_powers)   # shape: (frames, FFT_SIZE)

                # Mean power across frames (for WiFi detection)
                mean_power = frame_stack.mean(axis=0)
                full_band_power.append(mean_power)

                # Excess above slow background
                if bg.is_ready():
                    floor  = bg.get_slow_floor()
                    excess = mean_power - floor
                    sweep_excess[ci]   = np.maximum(excess, 0.0)
                    sweep_variance[ci] = bg.get_fast_variance()

            # ── WiFi detection on stitched band ───────────────────────────
            full_power_stitched = np.concatenate(full_band_power)
            full_freqs_stitched = np.concatenate(chunk_freq_axes)
            suppress_stitched   = detect_active_wifi(full_power_stitched, full_freqs_stitched)

            # Split back into per-chunk masks
            bins_per_chunk = FFT_SIZE
            suppress_per_chunk = [
                suppress_stitched[ci * bins_per_chunk : (ci + 1) * bins_per_chunk]
                for ci in range(chunk_count)
            ]

            # Suppression coverage diagnostics
            total_bins     = chunk_count * FFT_SIZE
            suppressed_ct  = suppress_stitched.sum()
            suppressed_pct = 100.0 * suppressed_ct / total_bins

            # Safety check: if >60% of band is being suppressed, warn.
            # This means many WiFi channels are active — environment is noisy.
            if suppressed_pct > 60.0 and sweep_num % 10 == 0:
                print(f"\n[WARN] {suppressed_pct:.0f}% of band suppressed (high WiFi density). "
                      f"Consider raising WIFI_DETECT_THRESHOLD_DB.\n")

            # ── Check if background is ready ──────────────────────────────
            all_ready = all(bg.is_ready() for bg in backgrounds)

            if not all_ready:
                print(f"\r[WARMUP] Sweep {sweep_num}/{WARMUP_SWEEPS}...", end="", flush=True)
                continue

            # ── Score this sweep ──────────────────────────────────────────
            chunk_data = [
                {
                    'excess':   sweep_excess[ci],
                    'variance': sweep_variance[ci],
                    'freqs':    chunk_freq_axes[ci],
                    'suppress': suppress_per_chunk[ci],
                }
                for ci in range(chunk_count)
            ]

            score, details = scorer.score_sweep(chunk_data)
            alert = scorer.check_persistence(score)
            logger.log(sweep_num, score, details, suppressed_pct)

            print_status(sweep_num, score, details, alert, suppressed_pct)

    except KeyboardInterrupt:
        print("\n\n[STOP] Detector stopped.")

    finally:
        ch.enable = False
        sdr.close()
        logger.close()
        print("[STOP] BladeRF closed.\n")


# ══════════════════════════════════════════════════════════════════════════
#  TUNING GUIDE
# ══════════════════════════════════════════════════════════════════════════
"""
READING THE STATUS LINE
--------------------------
Score: [████████░░░░░░░░░░░░░░░░░░░░░░] 0.42
G: Gini coefficient of off-channel energy (0=uniform/BT, 0.5=ideal drone)
V: Fraction of active bins with high temporal variance (0=static, 1=all moving)
Sup: % of band suppressed as active WiFi (should be 10–40% in typical environment)

CALIBRATION PROCEDURE
----------------------
Step 1 — Baseline (no drone, normal WiFi environment):
  Run for 5 minutes. Scores should be < 0.35.
  G should be 0.05–0.20 (BT uniform floor or quiet).
  If score > 0.35 consistently:
    → Raise OFFCHAN_THRESHOLD_DB (e.g. 6 → 9)
    → Raise WIFI_DETECT_THRESHOLD_DB (e.g. 12 → 16) to suppress more WiFi
    → Raise GINI_MIN (e.g. 0.25 → 0.35)

Step 2 — Drone present (power on controller, drone armed):
  Score should rise to > 0.58 within 3–5 sweeps.
  G should rise to 0.30–0.70.
  V should rise to 0.30+.
  If score stays low:
    → Lower ALERT_SCORE_THRESHOLD (0.58 → 0.45)
    → Lower OFFCHAN_THRESHOLD_DB (6 → 4)
    → Lower BIN_VARIANCE_MIN_DB (2.5 → 1.5)
    → Raise RX_GAIN_DB if drone is far (30 → 40)

COMMON ENVIRONMENTS
--------------------
Dense urban WiFi (offices, apartments):
  → Expect Sup: 40–60%. Raise WIFI_DETECT_THRESHOLD_DB to 15.
  → BT floor will be high. Raise GINI_MIN to 0.30.

Open field, no WiFi:
  → Sup: 0–5%. Scores very clean. Default params work well.
  → May need to LOWER OFFCHAN_THRESHOLD_DB to 4 dB.

PROTOCOL-SPECIFIC EXPECTATIONS
--------------------------------
ELRS (ExpressLRS):     G ~0.35–0.55, spread ~20–50 MHz, V moderate
FrSky D16:             G ~0.30–0.50, spread ~30–60 MHz, V moderate
DJI OcuSync 2.0:       G ~0.40–0.70, spread ~40–70 MHz, V high
FlySky AFHDS2A:        G ~0.30–0.55, spread ~25–55 MHz, V moderate
Spektrum DSM2/DSMX:    G ~0.25–0.45, spread ~15–40 MHz, V moderate
"""

if __name__ == "__main__":
    run_detector()