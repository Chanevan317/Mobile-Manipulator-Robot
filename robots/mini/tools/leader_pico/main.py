# Mini leader: Pico (MicroPython) program that reads the 14 AS5600 encoders and sends them to the PC over USB.
# Copy to the Pico as main.py (Thonny, or: mpremote cp main.py :main.py). It starts on power-up.
#
# Bus: I2C0, GP4 = SDA, GP5 = SCL -> two TCA9548A switches: left arm 0x70, right arm 0x71; channels 0..6 = shoulder
# pitch .. gripper. Every AS5600 has the SAME address (0x36), so only ONE switch channel may be on at a time: the
# program turns the other switch fully off before it uses one (else two encoders answer at once and the reads clash).
#
# Commands (type a line, Enter):
#   S        stream: one line per frame  "A <ms> <14 angles 0..4095, -1 = read failed> <error count since start>"
#   X        stop streaming
#   T [n]    bus test, n frames (default 1000): per encoder errors, magnet status, noise; prints PASS / CHECK
#   F <hz>   I2C speed (default 100000; try 50000 if the test shows errors)
#   R <hz>   stream rate in frames/s (default 60; 0 = as fast as possible)
#   P        I2C scan of every switch channel
import sys, time, select
from machine import I2C, Pin

SDA, SCL = 4, 5
MUX = (0x70, 0x71)
NCH = 7
ENC = 0x36
RAW_ANGLE, STATUS = 0x0C, 0x0B
NAMES = ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'forearm_roll', 'wrist_pitch', 'wrist_pan', 'gripper')
RETRIES = 2

freq = 100000
rate = 60
i2c = None
cur = [None, None]          # channel byte currently set on each switch (None = unknown)
errors = 0


def bus_reset():
    """free a stuck bus (a slave holding SDA low): 9 clock pulses by hand, then a STOP, then a fresh I2C"""
    global i2c
    scl = Pin(SCL, Pin.OPEN_DRAIN, value=1); sda = Pin(SDA, Pin.OPEN_DRAIN, value=1)
    for _ in range(9):
        scl.value(0); time.sleep_us(5); scl.value(1); time.sleep_us(5)
    sda.value(0); time.sleep_us(5); scl.value(1); time.sleep_us(5); sda.value(1); time.sleep_us(5)
    i2c = I2C(0, sda=Pin(SDA), scl=Pin(SCL), freq=freq)
    cur[0] = cur[1] = None


def set_mux(m, byte):
    if cur[m] != byte:
        i2c.writeto(MUX[m], bytes([byte])); cur[m] = byte


def select_ch(arm, ch):
    set_mux(1 - arm, 0)     # the other switch OFF first
    set_mux(arm, 1 << ch)


def read_reg(arm, ch, reg, n):
    global errors
    for k in range(RETRIES + 1):
        try:
            select_ch(arm, ch)
            return i2c.readfrom_mem(ENC, reg, n)
        except OSError:
            errors += 1
            cur[0] = cur[1] = None
            if k == RETRIES - 1: bus_reset()
    return None


def angle(arm, ch):
    b = read_reg(arm, ch, RAW_ANGLE, 2)
    return -1 if b is None else ((b[0] & 0x0F) << 8) | b[1]


def frame():
    return [angle(a, c) for a in (0, 1) for c in range(NCH)]


def scan():
    for a in (0, 1):
        for c in range(NCH):
            try:
                select_ch(a, c); found = [hex(x) for x in i2c.scan() if x not in MUX]
            except OSError:
                found = 'bus error'; bus_reset()
            print('left ' if a == 0 else 'right', c, NAMES[c], found)
    for a in (0, 1):
        try: set_mux(a, 0)
        except OSError: pass


def test(n):
    global errors
    e0 = errors
    fails = [0] * 14; s = [0.0] * 14; s2 = [0.0] * 14; cnt = [0] * 14; first = [None] * 14
    t0 = time.ticks_ms()
    for _ in range(n):
        for k, v in enumerate(frame()):
            if v < 0: fails[k] += 1; continue
            if first[k] is None: first[k] = v
            d = ((v - first[k] + 2048) % 4096) - 2048          # wrap-safe
            s[k] += d; s2[k] += d * d; cnt[k] += 1
    dt = time.ticks_diff(time.ticks_ms(), t0) / 1000
    print('%d frames in %.1f s = %.0f frames/s at %d Hz I2C; retried reads %d' % (n, dt, n / dt, freq, errors - e0))
    print('encoder               failed   noise(counts)  magnet')
    ok = True
    for k in range(14):
        arm, ch = divmod(k, NCH)
        st = read_reg(arm, ch, STATUS, 1)
        if st is None: mag = 'NO ANSWER'
        else:
            b = st[0]; mag = 'ok' if (b & 0x20) and not (b & 0x18) else 'NONE' if not (b & 0x20) else 'too WEAK (far)' if b & 0x10 else 'too STRONG (close)'
        sd = (max(s2[k] / cnt[k] - (s[k] / cnt[k]) ** 2, 0)) ** 0.5 if cnt[k] else -1
        bad = fails[k] > 0 or mag != 'ok' or sd > 3 or sd < 0
        ok = ok and not bad
        print('%-5s %-15s %6d   %10.1f    %s%s' % ('left' if arm == 0 else 'right', NAMES[ch], fails[k], sd, mag, '   <-- CHECK' if bad else ''))
    print('PASS' if ok and errors == e0 else ('CHECK (see above; retried reads alone are OK if failed = 0)' if ok else 'CHECK (see above)'))
    print('(keep the arms still during the test: noise is the spread of the reading at rest)')


def main():
    global freq, rate
    bus_reset()
    for a in (0, 1):
        try: set_mux(a, 0)
        except OSError: pass
    poll = select.poll(); poll.register(sys.stdin, select.POLLIN)
    streaming = False; nxt = time.ticks_ms(); line = ''
    print('mini leader ready (H for help)')
    while True:
        if poll.poll(0):
            ch = sys.stdin.read(1)
            if ch in '\r\n':
                cmd = line.strip().split(); line = ''
                if not cmd: continue
                c = cmd[0].upper()
                try:
                    if c == 'S': streaming = True
                    elif c == 'X': streaming = False
                    elif c == 'T': streaming = False; test(int(cmd[1]) if len(cmd) > 1 else 1000)
                    elif c == 'F': freq = int(cmd[1]); bus_reset(); print('I2C', freq, 'Hz')
                    elif c == 'R': rate = int(cmd[1]); print('rate', rate)
                    elif c == 'P': streaming = False; scan()
                    else: print('S stream, X stop, T [n] test, F <hz> I2C speed, R <fps> rate, P scan')
                except Exception as ex:
                    print('error:', ex)
            else:
                line += ch
        if streaming and (rate == 0 or time.ticks_diff(time.ticks_ms(), nxt) >= 0):
            if rate: nxt = time.ticks_add(nxt, 1000 // rate)
            if rate and time.ticks_diff(time.ticks_ms(), nxt) > 100: nxt = time.ticks_ms()   # fell behind: resync
            v = frame()
            print('A', time.ticks_ms(), ' '.join(str(x) for x in v), errors)


main()
