import json
from pathlib import Path

import pyaudio
import vosk

# The model folder lives in the home directory
model = vosk.Model(str(Path.home() / "vosk-model-small-en-us-0.15"))
rec = vosk.KaldiRecognizer(model, 16000)

# Open the microphone stream
p = pyaudio.PyAudio()
stream = p.open(format=pyaudio.paInt16, channels=1, rate=16000,
                input=True, frames_per_buffer=8192)

print('Listening. Say "terminate" to stop.')
try:
    while True:
        data = stream.read(4096, exception_on_overflow=False)
        if rec.AcceptWaveform(data):  # true when a phrase has ended
            text = json.loads(rec.Result())["text"]
            print(text)
            if "terminate" in text:
                break
finally:
    stream.close()
    p.terminate()
