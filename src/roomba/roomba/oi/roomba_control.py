"""Roomba 600 Open Interface. Call a method; the serial bytes are handled here."""
import struct
import time

from roomba.serial.gbyte import SerialSource

STRAIGHT = 32768   # drive() radius: straight
TURN_CW = -1       # drive() radius: spin clockwise
TURN_CCW = 1       # drive() radius: spin counter-clockwise

MM_PER_INCH = 25.4
MM_PER_COUNT = 3.141592653589793 * 72.0 / 508.8   # 72 mm wheel, 508.8 counts/rev

# name -> (packet id, bytes, signed)
SENSORS = {
    'bumps_wheeldrops': (7, 1, False), 'wall': (8, 1, False),
    'cliff_left': (9, 1, False), 'cliff_front_left': (10, 1, False),
    'cliff_front_right': (11, 1, False), 'cliff_right': (12, 1, False),
    'virtual_wall': (13, 1, False), 'dirt_detect': (15, 1, False),
    'buttons': (18, 1, False), 'distance': (19, 2, True),
    'angle': (20, 2, True), 'charging_state': (21, 1, False),
    'voltage': (22, 2, False), 'current': (23, 2, True),
    'temperature': (24, 1, True), 'battery_charge': (25, 2, False),
    'battery_capacity': (26, 2, False), 'oi_mode': (35, 1, False),
    'right_encoder': (43, 2, False), 'left_encoder': (44, 2, False),
    'light_bumper': (45, 1, False),
}


def _clamp(x, lo, hi):
    return max(lo, min(hi, int(x)))


class Roomba(SerialSource):
    default_port = '/dev/ttyUSB0'
    default_baud = 115200
    timeout = 0.2

    def __init__(self, port=None, baud=None, serial_port=None):
        super().__init__(baud, port)  # gbyte takes (baud, port); None means default
        self.serial = serial_port   # pass a fake in tests

    
    #connection (close and "with" come from SerialSource)
    def open(self, wait=True):
        if self.serial is None:
            super().open()
        if wait:
            self.wait_for_roomba()
        else:
            self.start()

    def read(self, size=1):
        return self.serial.read(size)

    def _send(self, *data):
        buf = bytearray()
        for d in data:
            buf += d if isinstance(d, (bytes, bytearray)) else bytes([d & 0xFF])
        self.serial.write(bytes(buf))

    def wait_for_roomba(self):
        print("Waiting for Roomba... press Clean")
        while True:
            self.serial.write(bytes([128]))        # START
            time.sleep(0.1)
            self.serial.reset_input_buffer()
            self.serial.write(bytes([142, 7]))     # ask for sensor packet 7
            if self.read(1):                # any reply = it's awake and listening
                print("Roomba is awake")
                return
            time.sleep(0.2)

    #modes
    def start(self):
        self._send(128)

    def safe(self):
        self._send(131)
        time.sleep(0.1)

    def full(self):
        self._send(132)
        time.sleep(0.1)

    def power(self):
        self._send(133)

    def reset(self):
        self._send(7)

    def stop(self):
        self._send(173)

    #cleaning
    def clean(self):
        self._send(135)

    def spot(self):
        self._send(134)

    def dock(self):
        self._send(143)

    #driving
    def drive(self, velocity, radius=STRAIGHT, duration=0):
        """velocity mm/s (-500..500); radius mm (-2000..2000), STRAIGHT,
        TURN_CW or TURN_CCW. duration s: 0 = keep driving, otherwise drive
        for that long then stop."""
        v = _clamp(velocity, -500, 500)
        if radius not in (STRAIGHT, TURN_CW, TURN_CCW):
            radius = _clamp(radius, -2000, 2000)
        self._send(137, struct.pack('>HH', v & 0xFFFF, radius & 0xFFFF))
        if duration:
            time.sleep(duration)
            self.stop_moving()

    def drive_direct(self, left, right, duration=0):
        lf, rt = _clamp(left, -500, 500), _clamp(right, -500, 500)
        self._send(145, struct.pack('>hh', rt, lf))   # OI wants right first
        if duration:
            time.sleep(duration)
            self.stop_moving()

    def drive_pwm(self, left, right, duration=0):
        """Wheel motor PWM (-255..255). duration s: 0 = keep driving,
        otherwise drive for that long then stop."""
        lf, rt = _clamp(left, -255, 255), _clamp(right, -255, 255)
        self._send(146, struct.pack('>hh', rt, lf))   # OI wants right first
        if duration:
            time.sleep(duration)
            self.stop_moving()

    def stop_moving(self):
        self.drive_direct(0, 0)

    def forward(self, distance, unit='mm', speed=200):
        """Drive straight for distance ('mm' or 'inch'), then stop; negative
        goes backward. speed mm/s. Returns the mm travelled (negative if
        backward). Needs safe() or full() first."""
        target = distance * {'mm': 1, 'inch': MM_PER_INCH}[unit]
        speed = _clamp(abs(speed), 20, 500)
        velocity = speed if target >= 0 else -speed
        last = self.encoders()
        counts = [0, 0]
        travelled = 0.0
        deadline = time.monotonic() + 2 * abs(target) / speed + 2   # if stuck
        try:
            self.drive_direct(velocity, velocity)
            while abs(travelled) < abs(target) and time.monotonic() < deadline:
                time.sleep(0.02)
                now = self.encoders()
                for i in range(2):   # encoders wrap at 65536
                    counts[i] += (now[i] - last[i] + 32768) % 65536 - 32768
                last = now
                travelled = sum(counts) / 2 * MM_PER_COUNT
        finally:
            self.stop_moving()
        return travelled

    #motors / lights / sound
    def motors(self, main_brush=False, vacuum=False, side_brush=False):
        self._send(138, side_brush << 0 | vacuum << 1 | main_brush << 2)

    def leds(self, debris=False, spot=False, dock=False, check_robot=False,
             color=0, intensity=0):
        """Power LED: color 0 green .. 255 red, intensity 0..255."""
        self._send(139, debris | spot << 1 | dock << 2 | check_robot << 3,
                   _clamp(color, 0, 255), _clamp(intensity, 0, 255))

    def digits(self, text):
        """Show up to 4 ASCII characters on the display."""
        self._send(164, text.ljust(4)[:4].encode('ascii'))

    def song(self, number, notes):
        """number 0..3, notes = [(midi_note, duration_in_64ths), ...] max 16."""
        self._send(140, number, len(notes),
                   b''.join(bytes([n, d]) for n, d in notes))

    def play(self, number):
        self._send(141, number)

    def beep(self):
        self.song(3, [(72, 16)])
        self.play(3)

    #sensors
    def sensor(self, name):
        """e.g. r.sensor('voltage') -> int. See SENSORS for names."""
        pid, size, signed = SENSORS[name]
        self.serial.reset_input_buffer()
        self._send(142, pid)
        data = self.read(size)
        if len(data) != size:
            raise TimeoutError(f'no reply for {name}')
        return int.from_bytes(data, 'big', signed=signed)

    def encoders(self):
        """(left, right) raw wheel encoder counts, 16-bit, wrap at 65535."""
        return self.sensor('left_encoder'), self.sensor('right_encoder')

    def bumpers(self):
        b = self.sensor('bumps_wheeldrops')
        return {'bump_right': bool(b & 1), 'bump_left': bool(b & 2),
                'wheeldrop_right': bool(b & 4), 'wheeldrop_left': bool(b & 8)}
