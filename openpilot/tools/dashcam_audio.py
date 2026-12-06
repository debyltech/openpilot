#!/usr/bin/env python3
"""NAP: road video plus the cabin mic audio as one mp4, made locally (the audio never uploads; see athenad).

Copy the segments off the car over the LAN first, e.g.
  rsync -a comma@192.168.2.233:/data/media/0/realdata/0000008c--f7ca1e3192--{1,2} ~/dashcam/
then
  tools/dashcam_audio.py ~/dashcam/0000008c--f7ca1e3192--1 ~/dashcam/0000008c--f7ca1e3192--2 -o drive.mp4
"""
import argparse
import os
import subprocess
import tempfile

import numpy as np

from openpilot.tools.lib.logreader import LogReader

FPS = 20


def segment_audio(rlog: str) -> tuple[np.ndarray, int]:
  """The segment's audio as int16 PCM, one sample slot per frame time, so dropped chunks stay silent instead of shifting."""
  frames, chunks, rate = [], [], 16000
  for m in LogReader(rlog):
    if m.which() == "narrowRoadEncodeIdx":
      frames.append(m.logMonoTime)
    elif m.which() == "rawAudioData":
      rate = m.rawAudioData.sampleRate
      chunks.append((m.logMonoTime, np.frombuffer(m.rawAudioData.data, np.int16)))
  pcm = np.zeros(int(len(frames) / FPS * rate), np.int16)
  for t, x in chunks:
    s = int((t - frames[0]) / 1e9 * rate) - len(x)  # a chunk is published when it ends
    lo, hi = max(s, 0), min(s + len(x), len(pcm))
    if hi > lo:
      pcm[lo:hi] = x[lo - s:hi - s]
  return pcm, rate


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("segments", nargs="+", help="segment folders in order, each holding fcamera.hevc and rlog.zst")
  ap.add_argument("-o", "--output", default="dashcam.mp4")
  a = ap.parse_args()

  with tempfile.TemporaryDirectory() as tmp:
    video, audio = os.path.join(tmp, "road.hevc"), os.path.join(tmp, "mic.pcm")
    rate = 16000
    with open(video, "wb") as v, open(audio, "wb") as au:
      for seg in a.segments:
        with open(os.path.join(seg, "fcamera.hevc"), "rb") as f:
          v.write(f.read())
        rlog = next(p for p in (os.path.join(seg, "rlog.zst"), os.path.join(seg, "rlog")) if os.path.exists(p))
        pcm, rate = segment_audio(rlog)
        au.write(pcm.tobytes())
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-r", str(FPS), "-i", video,
                    "-f", "s16le", "-ar", str(rate), "-ac", "1", "-i", audio,
                    "-c:v", "copy", "-tag:v", "hvc1", "-c:a", "aac", a.output], check=True)
  print(a.output)


if __name__ == "__main__":
  main()
