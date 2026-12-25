import json
import subprocess
import sys
from pathlib import Path

import vosk

# Mic to record from. On the Pi: python3 voicetotext.py plughw:CARD=WEBCAM
device = sys.argv[1] if len(sys.argv) > 1 else "default"

# The model folder lives in the home directory
model = vosk.Model(str(Path.home() / "vosk-model-small-en-us-0.15"))
rec = vosk.KaldiRecognizer(model, 16000)

# arecord sends raw 16 kHz mono audio to this script
mic = subprocess.Popen(
    ["arecord", "-q", "-D", device, "-f", "S16_LE", "-r", "16000", "-c", "1",
     "-t", "raw"],
    stdout=subprocess.PIPE)

print('Listening. Say "terminate" to stop.')
try:
    while data := mic.stdout.read(8000):  # a quarter second of audio
        if rec.AcceptWaveform(data):  # true when a phrase has ended
            text = json.loads(rec.Result())["text"]
            print(text)
            if "terminate" in text:
                break
finally:
    mic.terminate()
