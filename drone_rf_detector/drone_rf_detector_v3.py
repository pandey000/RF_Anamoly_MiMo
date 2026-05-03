"""
=============================================================================
DRONE RF DETECTOR v3 — BladeRF 2.0 micro xA4
=============================================================================

v3 CHANGES FROM v2
-------------------
1. Scoring stability fix:
   - Replaced alpha-smoothed score with a "score floor with slow decay"
   - Once score rises, it decays slowly (not reactively pulled down by
     single bad sweeps)
   - persistence check: requires consecutive above-threshold sweeps,
     not a loose 5/10 majority vote

2. MIMO AoA added (Phase Difference of Arrival):
   - Uses RX_X2 layout — both AD9361 RX channels sampled simultaneously
   - Shared LO = coherent phase → valid interferometry
   - Per-detected-frequency phase difference → bearing angle
   - Requires two antennas at known separation (λ/2 = 62mm at 2.4 GHz)
   - Output: azimuth angle in degrees (±90° from broadside)
   - ±180° ambiguity inherent to single-baseline 1D interferometry

AOA PHYSICAL SETUP
-------------------
Antenna baseline: exactly 62mm tip-to-tip, horizontally aligned.
Both antennas identical (same model, same cable length to BladeRF).
RX1 = left antenna, RX2 = right antenna (or vice versa — just be consistent).
Mount on a rigid non-conductive bracket for best results.

AOA ACCURACY EXPECTATIONS
---------------------------
± 10–20° in practice at 15+ dB SNR.
Degrades significantly below 10 dB SNR.
Multipath (reflections indoors) will cause errors — works best outdoors
or with some ground clearance.

=============================================================================
"""

import os
import sys
import time
import csv
import math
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
# FPGA_IMAGE     = r"C:/Users/User/CUAS_RF/hostedxA4-latest.rbf"
SAMPLE_RATE    = 20_000_000
FFT_SIZE       = 2048
BUFFER_SAMPLES = 8192
RX_GAIN_DB     = 20

SCAN_CHUNKS_HZ = [
    2_410_000_000,
    2_430_000_000,
    2_450_000_000,
    2_470_000_000,
]

FRAMES_PER_CHUNK = 60
SETTLE_TIME_S    = 0.06

# ══════════════════════════════════════════════════════════════════════════
#  BACKGROUND MODEL CONFIG
# ══════════════════════════════════════════════════════════════════════════

BG_SLOW_FRAMES = 120
BG_FAST_FRAMES = 8
WARMUP_SWEEPS  = 4

# ══════════════════════════════════════════════════════════════════════════
#  WIFI / BLE SUPPRESSION
# ══════════════════════════════════════════════════════════════════════════

WIFI_CHANNEL_CENTRES_HZ = np.array([
    2_412e6, 2_417e6, 2_422e6, 2_427e6, 2_432e6,
    2_437e6, 2_442e6, 2_447e6, 2_452e6, 2_457e6,
    2_462e6, 2_467e6, 2_472e6
])

WIFI_DETECT_THRESHOLD_DB  = 22.0
WIFI_SUPPRESS_HALF_BW_HZ  = 8_000_000

BLE_CHANNELS_HZ = [2_402e6, 2_426e6, 2_480e6]
BLE_HALF_BW_HZ  = 1_500_000

# ══════════════════════════════════════════════════════════════════════════
#  DETECTION PARAMETERS
# ══════════════════════════════════════════════════════════════════════════

OFFCHAN_THRESHOLD_DB  = 12.0
GINI_MIN              = 0.25
GINI_MAX              = 0.90
BIN_VARIANCE_MIN_DB   = 6.5
ALERT_SCORE_THRESHOLD = 0.53

# Score floor decay rate: after a detection, how fast does the floor drop?
# 0.05 = drops 0.05 per sweep. At 0.53 threshold, takes ~5 sweeps to fully clear.
SCORE_FLOOR_DECAY     = 0.04

# Consecutive sweeps above threshold needed to trigger alert
# (stricter than the v2 5/10 majority vote)
MIN_CONSECUTIVE_SWEEPS = 4

# ══════════════════════════════════════════════════════════════════════════
#  AOA CONFIG
# ══════════════════════════════════════════════════════════════════════════

AOA_ENABLED           = True      # Set False if running single-antenna mode

# Physical antenna separation in metres.
# λ/2 at 2.4 GHz = c / (2 * f) = 3e8 / (2 * 2.44e9) ≈ 0.0615 m
# Measure your actual separation and set this accurately.
AOA_BASELINE_M        = 0.062     # 62mm — adjust to your exact physical setup

# Speed of light
C_MS                  = 3e8

# Phase difference averaging: how many FFT frames to average per AoA estimate
AOA_FRAMES            = 20

# Frequency bins to use for AoA — we use the strongest off-channel bins
# detected in the detection sweep. N bins averaged for robustness.
AOA_BINS_TO_USE       = 16

# Phase calibration offset (radians). Set to 0.0 initially, then calibrate
# with a known-direction source and adjust until bearing reads correctly.
# See calibration procedure at bottom of file.
AOA_PHASE_CAL_RAD     = 0.0

# ══════════════════════════════════════════════════════════════════════════
#  UTILITIES
# ══════════════════════════════════════════════════════════════════════════

def freq_axis(center_hz):
    return np.linspace(
        center_hz - SAMPLE_RATE / 2,
        center_hz + SAMPLE_RATE / 2,
        FFT_SIZE,
        endpoint=False
    )


def iq_to_complex(raw_bytes, window):
    """Return normalised complex samples (not yet FFT'd)."""
    iq = np.frombuffer(raw_bytes, dtype=np.int16).astype(np.float32)
    iq /= 2048.0
    n = len(iq) // 2
    return (iq[0::2] + 1j * iq[1::2]) * window[:n]


def complex_to_power_db(samples):
    """FFT of complex samples → dBFS power spectrum."""
    fft_out = np.fft.fftshift(np.fft.fft(samples, n=FFT_SIZE))
    return 10.0 * np.log10(np.abs(fft_out) ** 2 + 1e-12)


def gini_coefficient(values):
    v = np.sort(np.abs(values))
    n = len(v)
    if n == 0 or v.sum() == 0:
        return 0.0
    cumulative = np.cumsum(v)
    return (n + 1 - 2 * cumulative.sum() / cumulative[-1]) / n


def detect_active_wifi(power_db, freqs):
    band_floor   = np.percentile(power_db, 20)
    suppress     = np.zeros(len(freqs), dtype=bool)

    for ch_f in WIFI_CHANNEL_CENTRES_HZ:
        near = np.abs(freqs - ch_f) < 1_000_000
        if not np.any(near):
            continue
        peak = np.max(power_db[near])
        if peak - band_floor > WIFI_DETECT_THRESHOLD_DB and peak > -60:
            suppress |= np.abs(freqs - ch_f) < WIFI_SUPPRESS_HALF_BW_HZ

    for ch_f in BLE_CHANNELS_HZ:
        suppress |= np.abs(freqs - ch_f) < BLE_HALF_BW_HZ

    if suppress.sum() / len(suppress) > 0.60:
        suppress[:] = False   # safety: never suppress more than 60%

    return suppress


# ══════════════════════════════════════════════════════════════════════════
#  BACKGROUND MODEL
# ══════════════════════════════════════════════════════════════════════════

class DualBackground:
    def __init__(self, n_bins, slow_len, fast_len):
        self.n_bins   = n_bins
        self.slow_buf = np.full((slow_len, n_bins), -110.0, dtype=np.float32)
        self.fast_buf = np.full((fast_len, n_bins), -110.0, dtype=np.float32)
        self.slow_idx = 0
        self.fast_idx = 0
        self.slow_len = slow_len
        self.fast_len = fast_len
        self.frames_seen = 0

    def update(self, fft_db):
        fft_db = fft_db[:self.n_bins]
        self.fast_buf[self.fast_idx] = fft_db
        self.fast_idx = (self.fast_idx + 1) % self.fast_len

        if self.frames_seen > self.slow_len // 2:
            current_floor = np.median(self.slow_buf, axis=0)
            excess = np.mean(np.maximum(fft_db - current_floor - 8.0, 0))
            if excess > 3.0:
                self.frames_seen += 1
                return   # don't learn anomaly into slow background

        self.slow_buf[self.slow_idx] = fft_db
        self.slow_idx = (self.slow_idx + 1) % self.slow_len
        self.frames_seen += 1

    def get_slow_floor(self):
        return np.median(self.slow_buf, axis=0)

    def get_fast_variance(self):
        return np.std(self.fast_buf, axis=0)

    def is_ready(self):
        return self.frames_seen > max(self.slow_len // 3, 20)


# ══════════════════════════════════════════════════════════════════════════
#  DRONE SCORER — v3 STABILITY FIX
# ══════════════════════════════════════════════════════════════════════════

class DroneScorer:
    """
    v3 change: replaced alpha-smoothed score with score floor + slow decay.

    Behaviour:
    - Raw composite score computed each sweep (unchanged from v2).
    - Displayed/logged score = max(raw_score, score_floor).
    - score_floor = max previous score, decays by SCORE_FLOOR_DECAY per sweep.
    - This means: once score rises to 0.55, it won't immediately drop to 0.33
      on one bad sweep — it decays at 0.04/sweep instead.
    - Alert fires when N consecutive sweeps exceed threshold (strict).
    - Alert holds for HOLD_SWEEPS after last consecutive trigger.
    """

    def __init__(self):
        self.raw_scores    = collections.deque(maxlen=30)
        self.score_floor   = 0.0
        self.consec_above  = 0        # consecutive sweeps above threshold
        self.hold_counter  = 0
        HOLD_SWEEPS        = 6        # sweeps to hold alert after trigger
        self._hold_max     = HOLD_SWEEPS

    def score_sweep(self, chunk_data):
        all_excess   = np.concatenate([d['excess']   for d in chunk_data])
        all_variance = np.concatenate([d['variance'] for d in chunk_data])
        all_suppress = np.concatenate([d['suppress'] for d in chunk_data])
        all_freqs    = np.concatenate([d['freqs']    for d in chunk_data])

        active_bins  = ~all_suppress
        excess_open  = all_excess[active_bins]
        var_open     = all_variance[active_bins]
        freqs_open   = all_freqs[active_bins]
        n_open       = active_bins.sum()

        if n_open < 50:
            return 0.0, {"reason": "too few open bins", "open_bins": int(n_open)}

        above_thresh    = excess_open > OFFCHAN_THRESHOLD_DB
        energy_fraction = above_thresh.sum() / n_open

        excess_clipped  = np.maximum(excess_open, 0.0)
        gini            = gini_coefficient(excess_clipped)
        gini_in_range   = GINI_MIN <= gini <= GINI_MAX
        gini_score      = float(np.clip(1.0 - abs(gini - 0.50) / 0.50, 0, 1))

        if above_thresh.sum() > 0:
            var_of_active     = var_open[above_thresh]
            high_var_fraction = (var_of_active > BIN_VARIANCE_MIN_DB).sum() / above_thresh.sum()
        else:
            high_var_fraction = 0.0

        fhss_mask       = above_thresh & (var_open > BIN_VARIANCE_MIN_DB)
        n_fhss          = fhss_mask.sum()
        spread_mhz      = 0.0

        if n_fhss >= 5:
            cfreqs     = freqs_open[fhss_mask]
            spread_mhz = (cfreqs.max() - cfreqs.min()) / 1e6

        # Energy score with penalty for over-saturation
        if energy_fraction <= 0.45:
            s_energy = float(np.clip((energy_fraction - 0.05) / 0.25, 0, 1))
        else:
            s_energy = float(np.clip(1.0 - (energy_fraction - 0.45) / 0.40, 0, 1))

        s_gini     = gini_score if gini_in_range else 0.0
        s_variance = float(np.clip((high_var_fraction - 0.1) / 0.6, 0, 1))
        s_spread   = float(np.clip((spread_mhz - 15.0) / 40.0, 0, 1)) if high_var_fraction > 0.38 else 0.0

        raw = (
            0.35 * s_energy   +
            0.40 * s_variance +
            0.25 * s_spread
        )

        # ── Score floor with slow decay (v3 stability fix) ─────────────
        self.score_floor = max(self.score_floor - SCORE_FLOOR_DECAY, 0.0)
        self.score_floor = max(self.score_floor, raw)
        displayed_score  = self.score_floor

        self.raw_scores.append(raw)

        details = {
            "open_bins":       int(n_open),
            "energy_fraction": round(energy_fraction, 3),
            "gini":            round(gini, 3),
            "gini_in_range":   gini_in_range,
            "high_var_frac":   round(float(high_var_fraction), 3),
            "fhss_candidates": int(n_fhss),
            "spread_mhz":      round(spread_mhz, 1),
            "s_energy":        round(s_energy, 2),
            "s_variance":      round(s_variance, 2),
            "s_spread":        round(s_spread, 2),
            "raw_score":       round(raw, 3),
            "floor_score":     round(displayed_score, 3),
        }

        # Also expose strongest off-channel freq bins for AoA
        if n_fhss >= AOA_BINS_TO_USE:
            candidate_freqs = freqs_open[fhss_mask]
            candidate_excess = excess_open[fhss_mask]
            # Sort by excess power, take top N
            top_idx = np.argsort(candidate_excess)[-AOA_BINS_TO_USE:]
            details["aoa_target_freqs"] = candidate_freqs[top_idx].tolist()
        else:
            details["aoa_target_freqs"] = []

        return displayed_score, details

    def check_persistence(self, score):
        """
        Strict consecutive check + hold timer.
        Alert fires after MIN_CONSECUTIVE_SWEEPS in a row above threshold.
        Holds for _hold_max sweeps after last trigger.
        """
        if score >= ALERT_SCORE_THRESHOLD:
            self.consec_above += 1
        else:
            self.consec_above = 0

        if self.consec_above >= MIN_CONSECUTIVE_SWEEPS:
            self.hold_counter = self._hold_max

        if self.hold_counter > 0:
            self.hold_counter -= 1
            return True

        return False


# ══════════════════════════════════════════════════════════════════════════
#  AOA ENGINE — Phase Difference of Arrival (PDoA)
# ══════════════════════════════════════════════════════════════════════════

class AoAEstimator:
    """
    Single-baseline interferometric AoA using two coherent RX channels.

    Theory:
    -------
    For a plane wave arriving at angle θ from broadside (perpendicular to
    the antenna baseline):

        Phase difference  Δφ = 2π * d * sin(θ) / λ

    where:
        d = antenna separation (metres)
        λ = wavelength = c / f (metres)
        θ = angle from broadside (0° = directly in front, ±90° = end-on)

    Solving for θ:
        sin(θ) = Δφ * λ / (2π * d)
        θ       = arcsin(Δφ * λ / (2π * d))

    Valid range: Δφ ∈ [-π, π], which maps to θ ∈ [-90°, 90°].
    If d > λ/2, phase wraps and you get ambiguous results.

    Limitations:
    ------------
    - ±180° ambiguity: can't tell front from back with one baseline.
    - Multipath causes errors proportional to reflection strength.
    - Accuracy improves with SNR and number of averaged frames.
    - Phase offset between RX1 and RX2 PCB traces must be calibrated out.

    Cross-correlation method:
    -------------------------
    We compute the cross-spectrum (element-wise multiply of FFT(rx1) with
    conj(FFT(rx2))) at the target frequency bins. The angle of the resulting
    complex number is the phase difference Δφ.
    Averaging across multiple frames and multiple bins reduces noise.
    """

    def __init__(self):
        self.bearing_history = collections.deque(maxlen=10)

    def estimate(self, rx1_samples, rx2_samples, target_freqs_hz, center_hz):
        """
        Estimate bearing from two simultaneously captured IQ sample arrays
        and a list of target frequency bins (from the detection sweep).

        rx1_samples, rx2_samples: complex numpy arrays, same length
        target_freqs_hz:          list of target frequencies (Hz)
        center_hz:                centre frequency of this chunk

        Returns: bearing in degrees (float), or None if insufficient data.
        """
        if len(target_freqs_hz) == 0:
            return None

        n   = len(rx1_samples)
        fft1 = np.fft.fftshift(np.fft.fft(rx1_samples, n=FFT_SIZE))
        fft2 = np.fft.fftshift(np.fft.fft(rx2_samples, n=FFT_SIZE))

        # Cross-spectrum at target bins
        freqs = freq_axis(center_hz)
        phase_diffs = []

        for target_f in target_freqs_hz:
            # Find closest bin
            bin_idx = int(np.argmin(np.abs(freqs - target_f)))
            if bin_idx >= FFT_SIZE:
                continue

            cross = fft1[bin_idx] * np.conj(fft2[bin_idx])

            # Only use if both channels have reasonable signal level
            pwr1 = 20 * np.log10(np.abs(fft1[bin_idx]) + 1e-12)
            pwr2 = 20 * np.log10(np.abs(fft2[bin_idx]) + 1e-12)
            if pwr1 > -50 and pwr2 > -50:
                phase_diffs.append(np.angle(cross))

        if len(phase_diffs) < 3:
            return None

        # Circular mean of phase differences (handles ±π wrapping)
        mean_phase = np.angle(np.mean(np.exp(1j * np.array(phase_diffs))))

        # Apply calibration offset
        mean_phase -= AOA_PHASE_CAL_RAD

        # Wrap to [-π, π]
        mean_phase = (mean_phase + np.pi) % (2 * np.pi) - np.pi

        # Average across target frequencies for wavelength
        avg_freq = np.mean(target_freqs_hz)
        wavelength = C_MS / avg_freq

        # Compute sin(θ) = Δφ * λ / (2π * d)
        sin_theta = mean_phase * wavelength / (2 * np.pi * AOA_BASELINE_M)

        # Clamp to valid arcsin range (handles slight numerical overrun)
        sin_theta = float(np.clip(sin_theta, -1.0, 1.0))
        bearing_rad = math.asin(sin_theta)
        bearing_deg = math.degrees(bearing_rad)

        # Smooth over recent estimates
        self.bearing_history.append(bearing_deg)
        smoothed = float(np.mean(list(self.bearing_history)))

        return smoothed


# ══════════════════════════════════════════════════════════════════════════
#  LOGGER
# ══════════════════════════════════════════════════════════════════════════

class SweepLogger:
    def __init__(self, filename=None):
        if filename is None:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"drone_rf_log_{ts}.csv"
        self.file   = open(filename, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "timestamp", "sweep", "raw_score", "floor_score",
            "energy_fraction", "gini", "high_var_frac",
            "fhss_candidates", "spread_mhz", "suppressed_pct",
            "bearing_deg", "alert"
        ])
        self.file.flush()
        print(f"[LOG] {filename}")

    def log(self, sweep, score, details, suppressed_pct, bearing, alert):
        if not details:
            return
        self.writer.writerow([
            datetime.now().strftime("%H:%M:%S.%f")[:-3],
            sweep,
            details.get("raw_score"),
            details.get("floor_score"),
            details.get("energy_fraction"),
            details.get("gini"),
            details.get("high_var_frac"),
            details.get("fhss_candidates"),
            details.get("spread_mhz"),
            round(suppressed_pct, 1),
            round(bearing, 1) if bearing is not None else "",
            int(alert)
        ])
        self.file.flush()

    def close(self):
        self.file.close()


# ══════════════════════════════════════════════════════════════════════════
#  SDR INIT — MIMO (RX_X2)
# ══════════════════════════════════════════════════════════════════════════

def init_bladerf_mimo():
    """
    Initialise BladeRF in MIMO mode (both RX channels simultaneously).
    RX1 and RX2 share the same LO and clock — coherent phase relationship.
    Buffer size doubles: interleaved as [I1 Q1 I2 Q2 I1 Q1 ...].
    """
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

    # In RX_X2 layout, both channels tune together (same LO).
    # Setting frequency on ch0 sets both.
    ch0.frequency = SCAN_CHUNKS_HZ[0]

    sdr.sync_config(
        layout         = _bladerf.ChannelLayout.RX_X2,
        fmt            = _bladerf.Format.SC16_Q11,
        num_buffers    = 32,
        buffer_size    = BUFFER_SAMPLES,    # samples per channel per buffer
        num_transfers  = 16,
        stream_timeout = 5000
    )

    ch0.enable = True
    ch1.enable = True

    print(f"[INIT] MIMO RX_X2 ready. SR={SAMPLE_RATE/1e6:.0f} MSPS  Gain={RX_GAIN_DB} dB")
    return sdr, ch0, ch1


def init_bladerf_single():
    """Fallback: single RX channel (no AoA)."""
    sdr = bladerf.BladeRF()
    if not sdr.is_fpga_configured():
        sdr.load_fpga(FPGA_IMAGE)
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
    print(f"[INIT] Single RX ready. SR={SAMPLE_RATE/1e6:.0f} MSPS  Gain={RX_GAIN_DB} dB")
    return sdr, ch


def deinterleave_mimo(raw_bytes):
    """
    RX_X2 buffer format: I1 Q1 I2 Q2 I1 Q1 I2 Q2 ...
    Returns two complex arrays, one per channel.
    """
    iq = np.frombuffer(raw_bytes, dtype=np.int16).astype(np.float32) / 2048.0
    # 4 int16 values per sample pair: I1 Q1 I2 Q2
    i1 = iq[0::4]
    q1 = iq[1::4]
    i2 = iq[2::4]
    q2 = iq[3::4]
    return (i1 + 1j * q1), (i2 + 1j * q2)


# ══════════════════════════════════════════════════════════════════════════
#  DISPLAY
# ══════════════════════════════════════════════════════════════════════════

def bearing_arrow(deg):
    """Simple ASCII compass arrow for bearing."""
    if deg is None:
        return "  ---  "
    # Map -90…+90 to arrow characters
    if deg < -60:   return "◄◄◄    "
    if deg < -30:   return " ◄◄    "
    if deg < -10:   return "  ◄    "
    if deg < 10:    return "   ▲   "
    if deg < 30:    return "    ►  "
    if deg < 60:    return "    ►► "
    return               "    ►►►"


def print_status(sweep_num, score, details, alert, suppressed_pct, bearing):
    ts  = datetime.now().strftime("%H:%M:%S")
    bar = "█" * int(score * 30) + "░" * (30 - int(score * 30))

    if alert:
        bearing_str = f"{bearing:+.1f}°" if bearing is not None else "N/A"
        arrow       = bearing_arrow(bearing)
        print(f"\n{'='*66}")
        print(f"  ⚠  DRONE / FHSS ANOMALY DETECTED  ⚠   [{ts}]")
        print(f"  Score:    [{bar}] {score:.2f}  (raw: {details.get('raw_score','?')})")
        print(f"  Bearing:  {arrow}  {bearing_str} from broadside")
        print(f"            (0°=directly ahead, +°=right, -°=left)")
        if details:
            print(f"  Energy:   {details['energy_fraction']*100:.1f}% of open bins above threshold")
            print(f"  Gini:     {details['gini']:.2f}  Var: {details['high_var_frac']*100:.1f}%  "
                  f"Spread: {details['spread_mhz']:.1f} MHz")
            print(f"  Sup:      {suppressed_pct:.1f}% of band masked as WiFi")
        print(f"{'='*66}\n")
    else:
        raw   = details.get('raw_score', 0) if details else 0
        gini  = details.get('gini', 0) if details else 0
        varf  = details.get('high_var_frac', 0) if details else 0
        b_str = f"{bearing:+.0f}°" if bearing is not None else "---"
        print(
            f"\r[{ts}] #{sweep_num:4d} | "
            f"[{bar}]{score:.2f}(r:{raw:.2f}) | "
            f"G:{gini:.2f} V:{varf:.2f} | "
            f"Brg:{b_str:>5} | "
            f"Sup:{suppressed_pct:.0f}% | "
            f"{'↑BUILDING' if score > 0.35 else 'CLEAR    '}",
            end="", flush=True
        )


# ══════════════════════════════════════════════════════════════════════════
#  MAIN LOOP
# ══════════════════════════════════════════════════════════════════════════

def run_detector():
    print("\n" + "="*66)
    print("  DRONE RF DETECTOR v3 — BladeRF 2.0 micro xA4")
    print(f"  Mode: {'MIMO (Detection + AoA)' if AOA_ENABLED else 'Single RX (Detection only)'}")
    print("="*66 + "\n")

    # ── Hardware init ──────────────────────────────────────────────────────
    if AOA_ENABLED:
        try:
            sdr, ch0, ch1 = init_bladerf_mimo()
            mimo_mode = True
        except Exception as e:
            print(f"[WARN] MIMO init failed ({e}), falling back to single RX.")
            sdr, ch0 = init_bladerf_single()
            ch1 = None
            mimo_mode = False
    else:
        sdr, ch0 = init_bladerf_single()
        ch1 = None
        mimo_mode = False

    window       = np.blackman(BUFFER_SAMPLES)
    chunk_count  = len(SCAN_CHUNKS_HZ)
    backgrounds  = [DualBackground(FFT_SIZE, BG_SLOW_FRAMES, BG_FAST_FRAMES)
                    for _ in range(chunk_count)]
    freq_axes    = [freq_axis(f) for f in SCAN_CHUNKS_HZ]
    scorer       = DroneScorer()
    aoa          = AoAEstimator() if mimo_mode else None
    logger       = SweepLogger()

    # Buffer size: 4 bytes/sample for single, 8 bytes/sample for MIMO
    bytes_per_sample = 8 if mimo_mode else 4
    buf = bytearray(BUFFER_SAMPLES * bytes_per_sample)

    sweep_num = 0
    print("[INFO] Warming up background model...\n")

    try:
        while True:
            sweep_num  += 1
            sweep_exc   = [np.zeros(FFT_SIZE) for _ in range(chunk_count)]
            sweep_var   = [np.zeros(FFT_SIZE) for _ in range(chunk_count)]

            full_band_power = []

            for ci, center_hz in enumerate(SCAN_CHUNKS_HZ):
                ch0.frequency = center_hz
                time.sleep(SETTLE_TIME_S)

                bg           = backgrounds[ci]
                frame_powers = []

                for _ in range(FRAMES_PER_CHUNK):
                    sdr.sync_rx(buf, BUFFER_SAMPLES)

                    if mimo_mode:
                        s1, s2     = deinterleave_mimo(buf)
                        s1_w       = s1 * window[:len(s1)]
                        fft_db     = complex_to_power_db(s1_w)
                    else:
                        iq         = np.frombuffer(buf, dtype=np.int16).astype(np.float32) / 2048.0
                        n          = len(iq) // 2
                        s1_w       = (iq[0::2] + 1j * iq[1::2]) * window[:n]
                        fft_db     = complex_to_power_db(s1_w)

                    bg.update(fft_db)
                    frame_powers.append(fft_db)

                frame_stack = np.array(frame_powers)
                mean_power  = frame_stack.mean(axis=0)
                full_band_power.append(mean_power)

                if bg.is_ready():
                    floor              = bg.get_slow_floor()
                    sweep_exc[ci]      = np.maximum(mean_power - floor, 0.0)
                    sweep_var[ci]      = bg.get_fast_variance()

            # ── WiFi suppression ──────────────────────────────────────────
            pwr_stitched = np.concatenate(full_band_power)
            frq_stitched = np.concatenate(freq_axes)
            sup_stitched = detect_active_wifi(pwr_stitched, frq_stitched)

            sup_per_chunk = [
                sup_stitched[ci * FFT_SIZE:(ci + 1) * FFT_SIZE]
                for ci in range(chunk_count)
            ]
            suppressed_pct = 100.0 * sup_stitched.sum() / (chunk_count * FFT_SIZE)

            if not all(bg.is_ready() for bg in backgrounds):
                print(f"\r[WARMUP] Sweep {sweep_num}...", end="", flush=True)
                continue

            # ── Detection score ───────────────────────────────────────────
            chunk_data = [
                {
                    'excess':   sweep_exc[ci],
                    'variance': sweep_var[ci],
                    'freqs':    freq_axes[ci],
                    'suppress': sup_per_chunk[ci],
                }
                for ci in range(chunk_count)
            ]

            score, details = scorer.score_sweep(chunk_data)
            alert          = scorer.check_persistence(score)

            # ── AoA (only when alert is active) ───────────────────────────
            bearing = None

            if alert and mimo_mode and aoa is not None:
                target_freqs = details.get("aoa_target_freqs", [])

                if target_freqs:
                    # Find which chunk contains most of the target frequencies
                    avg_target = np.mean(target_freqs)
                    best_chunk = int(np.argmin([abs(avg_target - f) for f in SCAN_CHUNKS_HZ]))
                    best_center = SCAN_CHUNKS_HZ[best_chunk]

                    # Collect a fresh batch of MIMO frames at the best chunk frequency
                    ch0.frequency = best_center
                    time.sleep(SETTLE_TIME_S)

                    rx1_frames = []
                    rx2_frames = []

                    for _ in range(AOA_FRAMES):
                        sdr.sync_rx(buf, BUFFER_SAMPLES)
                        s1, s2 = deinterleave_mimo(buf)
                        rx1_frames.append(s1 * window[:len(s1)])
                        rx2_frames.append(s2 * window[:len(s2)])

                    # Average phase estimate across all AoA frames
                    bearings = []
                    for s1, s2 in zip(rx1_frames, rx2_frames):
                        b = aoa.estimate(s1, s2, target_freqs, best_center)
                        if b is not None:
                            bearings.append(b)

                    if bearings:
                        # Circular mean for angle averaging
                        bearing = float(np.degrees(
                            np.angle(np.mean(np.exp(1j * np.radians(bearings))))
                        ))

            logger.log(sweep_num, score, details, suppressed_pct, bearing, alert)
            print_status(sweep_num, score, details, alert, suppressed_pct, bearing)

    except KeyboardInterrupt:
        print("\n\n[STOP] Detector stopped.")

    finally:
        ch0.enable = False
        if ch1 is not None:
            ch1.enable = False
        sdr.close()
        logger.close()
        print("[STOP] BladeRF closed.\n")


if __name__ == "__main__":
    run_detector()


# ══════════════════════════════════════════════════════════════════════════
#  AOA CALIBRATION PROCEDURE
# ══════════════════════════════════════════════════════════════════════════
"""
PHASE CALIBRATION (AOA_PHASE_CAL_RAD)
---------------------------------------
The PCB traces from the AD9361 to the two SMA connectors on the BladeRF
are not perfectly equal length. This introduces a fixed phase offset
between RX1 and RX2 that must be calibrated out.

Procedure:
1. Place your two antennas exactly broadside to a known signal source
   (antenna baseline perpendicular to the direction of the source).
   The true bearing should be 0°.

2. Run the detector with AOA_PHASE_CAL_RAD = 0.0.
   Note the displayed bearing. Call it θ_error (in degrees).

3. Convert to radians: error_rad = θ_error * π / 180

4. Set AOA_PHASE_CAL_RAD = error_rad (positive or negative as needed).

5. Repeat — bearing should now read near 0° when pointed broadside.

ANTENNA SEPARATION
-------------------
Measure the physical distance between the two antenna elements (the
radiating part, not the connector base) with a ruler.
Set AOA_BASELINE_M to this value in metres.
62mm is correct for λ/2 at 2.44 GHz. Even 1–2mm error matters.

RESOLVING FRONT/BACK AMBIGUITY
--------------------------------
With a single baseline you cannot distinguish θ from (180° - θ).
Practical options:
  1. Use a directional antenna (e.g. patch or Yagi) for one port.
     Gain pattern asymmetry breaks the ambiguity.
  2. Physically rotate the baseline 90° and take a second measurement.
     Intersection of two bearing lines = unambiguous position.
  3. Add a third antenna (requires a 3-port SDR or a switch).

MULTIPATH / INDOORS
---------------------
Reflections from walls create ghost sources. AoA works best outdoors
with some elevation (antenna on a mast or rooftop).
If bearings are erratic, increase AOA_FRAMES for more averaging.
"""