# Mini leader: Pico (MicroPython) program that reads the 14 AS5600 encoders and sends them to the PC over USB.
# Copy to the Pico as main.py (Thonny, or: mpremote cp main.py :main.py). It starts on power-up.
#
# Bus: I2C0, GP4 = SDA, GP5 = SCL -> two TCA9548A switches: left arm 0x70, right arm 0x71; channels 0..6 = shoulder
# pitch .. gripper. Every AS5600 has the SAME address (0x36), so only ONE switch channel may be on at a time: the
# program turns the other switch fully off before it uses one (else two encoders answer at once and the reads clash).
#
# Commands (type a line, Enter):
#   S        stream: one line per frame  "A <ms> <14 angles 0..4095, -1 = read failed> <error count since start> <buttons>"
#            buttons = bit mask, 1 = pressed (debounced 20 ms): 1 HOLD, 2 EPISODE, 4 LIFT DOWN, 8 LIFT UP (pedals),
#            16 REST, 32 HEAD (case buttons). Taps / long presses are worked out on the PC.
#   X        stop streaming
#   T [n]    bus test, n frames (default 1000): per encoder errors, magnet status, noise; prints PASS / CHECK
#   F <hz>   I2C speed (default 100000; try 50000 if the test shows errors)
#   R <hz>   stream rate in frames/s (default 60; 0 = as fast as possible)
#   P        I2C scan of every switch channel
#   L r g b  status light colour, 0..255 each (shown at most 1/4 bright). The light turns YELLOW by itself whenever
#            no stream is running (the PC sets green / red / blue / white while it is linked)
#   B ms [hz] beep (buzzer, does not stop the stream; default 2000 Hz)
#   I        input check: prints each pedal / button, pressed or not (press them one by one)
#
# Controls (2026-12-23, docs/mini_build/06_leader.md): GP10..GP15 = HOLD, EPISODE, LIFT DOWN, LIFT UP, REST, HEAD, each
# switch to GND (pressed = 0) through the input board (4.7 k pull-up, 1 k series, 100 nF); GP16 = WS2812 data (330 R);
# GP17 = passive buzzer. The e-stop is NOT read here: it cuts the follower's servo power by itself.
import sys, time, select
from machine import I2C, Pin, PWM
try:
    import neopixel
except ImportError:
    neopixel = None

SDA, SCL = 4, 5
MUX = (0x70, 0x71)
NCH = 7
ENC = 0x36
RAW_ANGLE, STATUS = 0x0C, 0x0B
NAMES = ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'forearm_roll', 'wrist_pitch', 'wrist_pan', 'gripper')
RETRIES = 2
IN_PINS = (10, 11, 12, 13, 14, 15)
IN_NAMES = ('HOLD pedal', 'EPISODE pedal', 'LIFT DOWN pedal', 'LIFT UP pedal', 'REST button', 'HEAD button')
DEBOUNCE_MS = 20
LED_PIN, BUZ_PIN = 16, 17
LED_MAX = 64                # 1/4 brightness: a bare WS2812 at full white is blinding (and draws 60 mA)

freq = 100000
rate = 60
i2c = None
cur = [None, None]          # channel byte currently set on each switch (None = unknown)
errors = 0
inputs = [Pin(p, Pin.IN, Pin.PULL_UP) for p in IN_PINS]
btn_state = 0               # debounced mask
btn_raw = 0; btn_since = 0
led = neopixel.NeoPixel(Pin(LED_PIN), 1) if neopixel else None
led_rgb = None
buz = PWM(Pin(BUZ_PIN)); buz.duty_u16(0)
beep_end = None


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


def read_buttons():
    """debounced bit mask: a change counts once it has held for DEBOUNCE_MS"""
    global btn_state, btn_raw, btn_since
    raw = 0
    for k, p in enumerate(inputs):
        if p.value() == 0: raw |= 1 << k
    now = time.ticks_ms()
    if raw != btn_raw: btn_raw = raw; btn_since = now
    elif raw != btn_state and time.ticks_diff(now, btn_since) >= DEBOUNCE_MS: btn_state = raw
    return btn_state


def set_led(r, g, b):
    global led_rgb
    c = tuple(min(max(int(v), 0), 255) * LED_MAX // 255 for v in (r, g, b))
    if led and c != led_rgb:
        led[0] = c; led.write(); led_rgb = c


def beep(ms, hz=2000):
    global beep_end
    buz.freq(max(int(hz), 50)); buz.duty_u16(32768); beep_end = time.ticks_add(time.ticks_ms(), int(ms))


def beep_tick():
    global beep_end
    if beep_end is not None and time.ticks_diff(time.ticks_ms(), beep_end) >= 0:
        buz.duty_u16(0); beep_end = None


def input_check():
    """print each input until a key is typed: press the pedals / buttons one by one"""
    poll = select.poll(); poll.register(sys.stdin, select.POLLIN)
    print('press each pedal / button; any key + Enter to stop')
    last = None
    while not poll.poll(0):
        m = read_buttons()
        if m != last:
            print('  '.join(('[%s]' % n) if m & (1 << k) else n.lower() for k, n in enumerate(IN_NAMES)))
            last = m
        time.sleep_ms(5)
    sys.stdin.readline()


def stuck_check():
    """at power-up nothing should be pressed: a 0 here = a pedal held down, a short or a wire to GND"""
    time.sleep_ms(50)
    for k, p in enumerate(inputs):
        if p.value() == 0: print('WARNING: %s reads PRESSED at start (held down, shorted, or the GX12 / input board wired wrong)' % IN_NAMES[k])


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
    stuck_check()
    set_led(255, 200, 0); beep(80)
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
                    elif c == 'L': set_led(int(cmd[1]), int(cmd[2]), int(cmd[3]))
                    elif c == 'B': beep(int(cmd[1]), int(cmd[2]) if len(cmd) > 2 else 2000)
                    elif c == 'I': streaming = False; input_check()
                    else: print('S stream, X stop, T [n] test, F <hz> I2C speed, R <fps> rate, P scan, L r g b light, B ms [hz] beep, I inputs')
                    if c in ('X', 'T', 'P', 'I'): set_led(255, 200, 0)               # not streaming: yellow
                except Exception as ex:
                    print('error:', ex)
            else:
                line += ch
        read_buttons(); beep_tick()
        if streaming and (rate == 0 or time.ticks_diff(time.ticks_ms(), nxt) >= 0):
            if rate: nxt = time.ticks_add(nxt, 1000 // rate)
            if rate and time.ticks_diff(time.ticks_ms(), nxt) > 100: nxt = time.ticks_ms()   # fell behind: resync
            v = frame()
            print('A', time.ticks_ms(), ' '.join(str(x) for x in v), errors, read_buttons())


main()
