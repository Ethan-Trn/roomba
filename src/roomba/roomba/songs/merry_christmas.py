"""Play We Wish You a Merry Christmas on the Roomba's speaker."""
import time

from roomba.oi.roomba_control import Roomba

# MIDI note numbers
D, E, FS, G, A, B, C, HIGH_D = 62, 64, 66, 67, 69, 71, 72, 74

# Note lengths in 64ths of a second
SHORT, BEAT, LONG = 13, 26, 52

# The Roomba holds at most 16 notes per song, so each line is sent on its own
VERSE = [
    [(D, BEAT), (G, BEAT), (G, SHORT), (A, SHORT), (G, SHORT), (FS, SHORT),
     (E, BEAT), (E, BEAT)],
    [(E, BEAT), (A, BEAT), (A, SHORT), (B, SHORT), (A, SHORT), (G, SHORT),
     (FS, BEAT), (D, BEAT)],
    [(D, BEAT), (B, BEAT), (B, SHORT), (C, SHORT), (B, SHORT), (A, SHORT),
     (G, BEAT), (E, BEAT)],
    [(D, SHORT), (D, SHORT), (E, BEAT), (A, BEAT), (FS, BEAT), (G, LONG)],
]

# "Good tidings we bring"
TIDINGS = [
    [(D, BEAT), (G, BEAT), (G, BEAT), (G, BEAT), (FS, LONG)],
    [(FS, BEAT), (G, BEAT), (FS, BEAT), (E, BEAT), (D, LONG)],
    [(A, BEAT), (B, BEAT), (A, SHORT), (A, SHORT), (G, SHORT), (G, SHORT),
     (HIGH_D, BEAT), (D, BEAT)],
    VERSE[3],
]

LINES = VERSE + TIDINGS + VERSE

with Roomba('/dev/ttyUSB0') as r:
    r.safe()  # the speaker needs Safe or Full mode
    for notes in LINES:
        r.song(0, notes)
        time.sleep(0.05)
        r.play(0)
        # wait for this line to finish before sending the next one
        time.sleep(sum(length for _, length in notes) / 64 + 0.05)
