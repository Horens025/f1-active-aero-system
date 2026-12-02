"""
Generate synced voiceover narration clips for the F1 Active Aerodynamics explainer video.
Uses edge-tts + bundled imageio-ffmpeg to create padded per-scene audio and full_narration.wav.
"""

import asyncio
import json
import re
import subprocess
from pathlib import Path
import edge_tts
import imageio_ffmpeg

ROOT = Path(__file__).resolve().parent.parent
AUDIO_DIR = Path(__file__).resolve().parent / "audio"
AUDIO_DIR.mkdir(parents=True, exist_ok=True)
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()

VOICE = "en-US-AndrewNeural"

SCENES = [
    {
        "id": "scene_01_intro",
        "title": "Why F1 Cars Need Active Aerodynamics",
        "text": (
            "Why do Formula 1 cars need active aerodynamics? "
            "On long straights, aerodynamic drag limits top speed. "
            "Through corners, high downforce is essential to press the tires into the track for grip. "
            "Active aerodynamics resolves this conflict by dynamically changing wing angles "
            "between low-drag Straight Mode and high-downforce Corner Mode."
        ),
        "pad_after_s": 0.9,
    },
    {
        "id": "scene_02_cad",
        "title": "Multi-Element Wing CAD & CFD Domain",
        "text": (
            "First, we designed multi-element front and rear wings using inverted NACA airfoil profiles "
            "across four flap angles: zero degrees for Straight Mode, up to thirty degrees for Corner Mode. "
            "Each assembly sits inside a CFD fluid domain extending five chords upstream and ten chords downstream, "
            "with moving ground and boundary-layer inflation targeting y-plus between thirty and one hundred."
        ),
        "pad_after_s": 0.9,
    },
    {
        "id": "scene_03_flowfield",
        "title": "Flow Physics: Straight Mode vs. Corner Mode",
        "text": (
            "Look at the simulated flow around the front and rear wings at eighty meters per second. "
            "In zero-degree Straight Mode, air glides cleanly through the slot gap, "
            "slashing combined wing drag by seventy-five percent. "
            "At thirty degrees, strong circulation and ground-effect Venturi suction intensify beneath the mainplane, "
            "nearly doubling total wing downforce to seventeen kilonewtons."
        ),
        "pad_after_s": 1.0,
    },
    {
        "id": "scene_04_polars",
        "title": "Aerodynamic Polars & Lookup Tables",
        "text": (
            "Sweeping flap deflection from zero to thirty degrees reveals the aerodynamic trade-off. "
            "Downforce rises steeply up to twenty degrees before tapering, "
            "while induced and separation drag grow quadratically—reducing rear-wing efficiency "
            "from ten point nine down to three point five. "
            "These curves feed our lookup tables in MATLAB and Python."
        ),
        "pad_after_s": 0.9,
    },
    {
        "id": "scene_05_lap",
        "title": "Active Controller & 5.8 km Circuit Lap Simulation",
        "text": (
            "Our active controller switches to zero-degree Straight Mode whenever speed exceeds "
            "one hundred ninety-eight kilometers per hour with minimal steering, "
            "and snaps back to thirty degrees during braking and cornering. "
            "Watch the five-point-eight kilometer lap simulation: "
            "Active Aero reaches three hundred sixty-nine kilometers per hour on straights "
            "while maintaining full high-downforce speed through every corner."
        ),
        "pad_after_s": 1.0,
    },
    {
        "id": "scene_06_results",
        "title": "Lap Time Comparison & Conclusions",
        "text": (
            "The lap-time comparison proves the advantage. "
            "Fixed High-Downforce finishes in eighty-two point two eight seconds, "
            "while Fixed Low-Drag loses cornering grip and finishes in eighty-three point nine nine seconds. "
            "Active Aero completes the lap in seventy-six point two five seconds—"
            "over six seconds faster per lap—delivering both top speed and cornering grip."
        ),
        "pad_after_s": 1.4,
    },
]


def get_audio_duration(path: Path) -> float:
    proc = subprocess.run(
        [FFMPEG, "-i", str(path)],
        capture_output=True,
        text=True,
        check=False,
    )
    m = re.search(r"Duration:\s*(\d+):(\d+):(\d+\.\d+)", proc.stderr)
    if not m:
        raise RuntimeError(f"Could not parse duration for {path}:\n{proc.stderr}")
    h, mins, secs = int(m.group(1)), int(m.group(2)), float(m.group(3))
    return h * 3600 + mins * 60 + secs


async def synth_all() -> None:
    manifest = []
    padded_wavs = []

    for idx, sc in enumerate(SCENES):
        mp3_path = AUDIO_DIR / f"{sc['id']}.mp3"
        wav_path = AUDIO_DIR / f"{sc['id']}_padded.wav"
        communicate = edge_tts.Communicate(sc["text"], VOICE, rate="+4%")
        await communicate.save(str(mp3_path))

        raw_dur = get_audio_duration(mp3_path)
        # Round total scene duration to exact 30 fps frame boundary
        fps = 30
        target_dur = raw_dur + sc["pad_after_s"]
        n_frames = int(round(target_dur * fps))
        exact_dur = n_frames / fps

        # Convert MP3 -> 44.1kHz stereo WAV padded with silence to exact_dur
        subprocess.run(
            [
                FFMPEG, "-y", "-i", str(mp3_path),
                "-af", f"apad=whole_dur={exact_dur:.6f}",
                "-t", f"{exact_dur:.6f}",
                "-ar", "44100", "-ac", "2",
                str(wav_path),
            ],
            check=True,
            capture_output=True,
        )

        padded_wavs.append(wav_path)
        manifest.append({
            "index": idx,
            "id": sc["id"],
            "title": sc["title"],
            "text": sc["text"],
            "raw_audio_s": round(raw_dur, 3),
            "scene_duration_s": round(exact_dur, 4),
            "n_frames": n_frames,
        })
        print(f"{sc['id']}: speech={raw_dur:.2f}s -> scene={exact_dur:.2f}s ({n_frames} frames)")

    concat_list = AUDIO_DIR / "concat.txt"
    with open(concat_list, "w", encoding="utf-8") as f:
        for w in padded_wavs:
            f.write(f"file '{w.as_posix()}'\n")

    full_wav = AUDIO_DIR / "full_narration.wav"
    subprocess.run(
        [
            FFMPEG, "-y", "-f", "concat", "-safe", "0",
            "-i", str(concat_list),
            "-c:a", "pcm_s16le",
            str(full_wav),
        ],
        check=True,
        capture_output=True,
    )

    with open(AUDIO_DIR / "scene_manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)

    total_frames = sum(item["n_frames"] for item in manifest)
    print(f"Full narration ready: {total_frames/30:.2f}s ({total_frames} frames) -> {full_wav}")


if __name__ == "__main__":
    asyncio.run(synth_all())
