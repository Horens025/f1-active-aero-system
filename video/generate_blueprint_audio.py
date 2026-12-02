"""
Synthesize a clean, original 30.0s stereo soundtrack (no voice) synced to the
F1 Active Aero Blueprint Showcase chapters, and mux it into:
  results/F1_Active_Aero_Blueprint_Showcase_Audio.mp4
"""

from pathlib import Path
import subprocess
import wave
import numpy as np
from scipy.signal import butter, sosfilt
import imageio_ffmpeg

ROOT = Path(__file__).resolve().parent.parent
VIDEO_DIR = Path(__file__).resolve().parent
RESULTS_DIR = ROOT / "results"
SILENT_MP4 = RESULTS_DIR / "F1_Active_Aero_Blueprint_Showcase.mp4"
AUDIO_WAV = VIDEO_DIR / "audio" / "blueprint_score.wav"
OUT_MP4 = RESULTS_DIR / "F1_Active_Aero_Blueprint_Showcase_Audio.mp4"
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()

SR = 44100
DUR = 30.0
N = int(SR * DUR)


def lowpass(sig: np.ndarray, cutoff_hz: float, order: int = 4) -> np.ndarray:
    sos = butter(order, np.clip(cutoff_hz / (0.5 * SR), 1e-4, 0.99), btype="low", output="sos")
    return sosfilt(sos, sig)


def bandpass(sig: np.ndarray, lo_hz: float, hi_hz: float, order: int = 3) -> np.ndarray:
    sos = butter(order, [lo_hz / (0.5 * SR), hi_hz / (0.5 * SR)], btype="band", output="sos")
    return sosfilt(sos, sig)


def add_stereo(mix: np.ndarray, t0: float, sig_l: np.ndarray, sig_r: np.ndarray | None = None):
    if sig_r is None:
        sig_r = sig_l
    i0 = max(0, int(round(t0 * SR)))
    i1 = min(N, i0 + len(sig_l))
    if i1 <= i0:
        return
    mix[i0:i1, 0] += sig_l[: i1 - i0]
    mix[i0:i1, 1] += sig_r[: i1 - i0]


def make_whoosh(dur_s: float = 0.65, center_hz: float = 700.0, amp: float = 0.14) -> np.ndarray:
    rng = np.random.default_rng(101)
    n_s = int(SR * dur_s)
    t = np.linspace(0, dur_s, n_s, endpoint=False)
    noise = rng.normal(0.0, 1.0, n_s)
    filtered = bandpass(noise, max(120.0, center_hz * 0.45), min(4500.0, center_hz * 1.9), order=3)
    env = np.sin(np.pi * t / dur_s) ** 2.2
    return filtered * env * amp


def make_ui_ping(freq_hz: float = 1174.66, dur_s: float = 0.28, amp: float = 0.08) -> np.ndarray:
    t = np.linspace(0, dur_s, int(SR * dur_s), endpoint=False)
    env = np.exp(-t * 18.0) * (1.0 - np.exp(-t * 250.0))
    tone = 0.7 * np.sin(2 * np.pi * freq_hz * t) + 0.3 * np.sin(2 * np.pi * freq_hz * 1.5 * t)
    return tone * env * amp


def make_sub_kick(dur_s: float = 0.26, amp: float = 0.28) -> np.ndarray:
    t = np.linspace(0, dur_s, int(SR * dur_s), endpoint=False)
    f_inst = 36.7 + 52.0 * np.exp(-t * 28.0)
    phase = 2 * np.pi * np.cumsum(f_inst) / SR
    env = np.exp(-t * 14.0) * (1.0 - np.exp(-t * 400.0))
    return np.sin(phase) * env * amp


def make_tick(dur_s: float = 0.045, amp: float = 0.045) -> np.ndarray:
    rng = np.random.default_rng(7)
    n_s = int(SR * dur_s)
    t = np.linspace(0, dur_s, n_s, endpoint=False)
    n = bandpass(rng.normal(0.0, 1.0, n_s), 2800.0, 7500.0, order=2)
    env = np.exp(-t * 95.0)
    return n * env * amp


def main():
    AUDIO_WAV.parent.mkdir(parents=True, exist_ok=True)
    t = np.linspace(0.0, DUR, N, endpoint=False)
    mix = np.zeros((N, 2), dtype=np.float64)

    # 1. Warm sub-bass & atmospheric stereo pad (Dm9 -> Bbmaj7 -> Csus2 -> Dm9)
    chords = [
        (0.0,  8.0, [36.71, 73.42, 110.00, 164.81, 174.61]),  # Dm9
        (8.0, 17.0, [29.14, 58.27, 116.54, 146.83, 174.61]),  # Bbmaj7
        (17.0, 26.0, [32.70, 65.41, 130.81, 146.83, 196.00]), # Csus2
        (26.0, 30.0, [36.71, 73.42, 110.00, 164.81, 220.00]), # Dm9 resolve
    ]

    pad_l = np.zeros(N)
    pad_r = np.zeros(N)
    for t_start, t_end, freqs in chords:
        mask = (t >= t_start) & (t < t_end)
        tc = t[mask] - t_start
        seg_dur = t_end - t_start
        fade = np.minimum(1.0, tc / 0.45) * np.minimum(1.0, (seg_dur - tc) / 0.45)

        seg_l = np.zeros_like(tc)
        seg_r = np.zeros_like(tc)
        for idx, f0 in enumerate(freqs):
            det = 0.35 if idx > 0 else 0.0
            # Soft warm harmonic stack
            seg_l += (0.55 if idx == 0 else 0.20) * (
                np.sin(2 * np.pi * (f0 - det) * tc)
                + 0.25 * np.sin(2 * np.pi * 2.0 * (f0 - det) * tc)
            )
            seg_r += (0.55 if idx == 0 else 0.20) * (
                np.sin(2 * np.pi * (f0 + det) * tc)
                + 0.25 * np.sin(2 * np.pi * 2.0 * (f0 + det) * tc)
            )
        pad_l[mask] += seg_l * fade
        pad_r[mask] += seg_r * fade

    # Gentle LFO breathing on the pad
    lfo = 0.78 + 0.22 * np.sin(2 * np.pi * 0.25 * t)
    mix[:, 0] += lowpass(pad_l, 420.0) * lfo * 0.34
    mix[:, 1] += lowpass(pad_r, 420.0) * lfo * 0.34

    # 2. Precision 120 BPM pulse (0.5s quarter sub-pulse + 0.25s subtle clock tick)
    kick = make_sub_kick()
    tick = make_tick()
    for step in range(int(DUR / 0.25)):
        ts = step * 0.25
        # Brief breath drop at 25.0..26.0s right before Chapter 06 final reveal
        if 25.0 <= ts < 26.0:
            continue
        if step % 2 == 0 and ts >= 0.5:
            add_stereo(mix, ts, kick * 0.90, kick * 0.90)
        if ts >= 3.5 and ts < 25.0:
            pan_l = 0.85 if (step % 2 == 0) else 1.15
            pan_r = 1.15 if (step % 2 == 0) else 0.85
            add_stereo(mix, ts, tick * pan_l, tick * pan_r)

    # 3. Chapter transition air-whooshes + clean UI harmonic micro-pings
    chapter_times = [3.5, 8.0, 12.0, 17.0, 21.5, 26.0]
    ping_notes = [880.0, 987.77, 1174.66, 1318.51, 1174.66, 1760.0]
    for tc, fn in zip(chapter_times, ping_notes):
        w = make_whoosh(0.60, center_hz=680.0, amp=0.14)
        p_sig = make_ui_ping(fn, 0.32, amp=0.075)
        add_stereo(mix, max(0.0, tc - 0.22), w * 0.9, w * 1.1)
        add_stereo(mix, tc, p_sig * 1.05, p_sig * 0.95)

    # 4. Wind-tunnel airflow swell during Ch03 FLOW PHYSICS (12.0 - 17.0 s)
    rng = np.random.default_rng(202)
    n_wind = int(SR * 5.0)
    tw = np.linspace(0.0, 5.0, n_wind, endpoint=False)
    wind_raw = bandpass(rng.normal(0.0, 1.0, n_wind), 220.0, 1400.0, order=2)
    wind_env = (np.sin(np.pi * tw / 5.0) ** 1.4) * (0.4 + 0.6 * np.clip((tw - 0.5) / 3.0, 0.0, 1.0))
    add_stereo(mix, 12.0, wind_raw * wind_env * 0.09, np.roll(wind_raw, 110) * wind_env * 0.09)

    # 5. Subtle active-flap actuator micro-snap at Ch04 mode switches (19.0s, 20.8s)
    for ts, f_sw in [(19.0, 784.0), (20.8, 1046.5)]:
        add_stereo(mix, ts, make_ui_ping(f_sw, 0.20, amp=0.065))

    # Master fade in/out & soft limiter
    fade_in = np.minimum(1.0, t / 0.35)
    fade_out = np.minimum(1.0, (DUR - t) / 1.10)
    mix *= (fade_in * fade_out)[:, None]
    mix = np.tanh(mix * 1.15) * 0.84

    pcm = np.clip(mix * 32767.0, -32767, 32767).astype(np.int16)
    with wave.open(str(AUDIO_WAV), "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        wf.writeframes(pcm.tobytes())

    # Mux audio onto existing 1080p silent blueprint MP4
    subprocess.run(
        [
            FFMPEG, "-y",
            "-i", str(SILENT_MP4),
            "-i", str(AUDIO_WAV),
            "-c:v", "copy",
            "-c:a", "aac", "-b:a", "192k",
            "-shortest",
            "-movflags", "+faststart",
            str(OUT_MP4),
        ],
        check=True,
        capture_output=True,
    )
    print(f"Created audio blueprint showcase: {OUT_MP4}")


if __name__ == "__main__":
    main()
