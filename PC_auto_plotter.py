"""Configure Romi through its existing serial menu; start later with blue button.

Requires: pip install pyserial
Romi must be running the blue-button taskuser.py and an unchanged working main.py.
"""
from time import monotonic
from math import isfinite
from serial import Serial, SerialException

SERIAL_PORT = "COM5"   # Change to Romi's COM port on your computer.
BAUDRATE = 115200
SERIAL_TIMEOUT = 0.25
PROMPT_TIMEOUT = 30.0

WHEEL_KP = 0.3
WHEEL_KI = 0.006
LINE_KP = 0.4
BASE_SPEED = 6.0       # rad/s
MAX_WHEEL_SPEED = 12.0 # rad/s


def wait_for(ser, expected):
    deadline = monotonic() + PROMPT_TIMEOUT
    while monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('utf-8', errors='replace').strip()
        if not line:
            continue
        print('Romi:', line)
        if line.startswith('Traceback') or line == '>>>':
            raise RuntimeError('Romi is not running the menu program; check startup.')
        if expected in line:
            return line
    raise TimeoutError('Did not receive: ' + expected)


def read_menu(ser):
    deadline = monotonic() + PROMPT_TIMEOUT
    menu = None
    while monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('utf-8', errors='replace').strip()
        if not line:
            continue
        print('Romi:', line)
        if line.startswith('Traceback') or line == '>>>':
            raise RuntimeError('Start main.py and finish startup before using this script.')
        if line.strip('| ').startswith('Line Sensing Control Menu'):
            menu = 'line'
        elif 'ME 4305 Romi Tuning Interface Help Menu' in line:
            menu = 'main'
        if 'Waiting For Input >>>' in line and menu:
            return menu
    raise TimeoutError('Could not identify an idle menu; check Romi startup.')


def set_value(ser, command, prompt, acknowledgement, value):
    text = format(value, '.12f').rstrip('0').rstrip('.') or '0'
    if len(text) > 24 or not isfinite(value) or float(text) != value:
        raise ValueError('Invalid menu value: ' + str(value))
    ser.write(command.encode('ascii'))
    wait_for(ser, prompt)
    ser.write((text + '\r').encode('ascii'))
    response = wait_for(ser, acknowledgement)
    accepted = float(response.split(acknowledgement, 1)[1].strip())
    if not isfinite(accepted) or abs(accepted - value) > max(1e-9, abs(value) * 1e-6):
        raise ValueError('Romi did not accept ' + command + '=' + text)
    wait_for(ser, 'Waiting For Input >>>')


def main():
    if (not all(isfinite(v) for v in (WHEEL_KP, WHEEL_KI, LINE_KP, BASE_SPEED, MAX_WHEEL_SPEED))
            or WHEEL_KP <= 0 or WHEEL_KI < 0 or LINE_KP <= 0
            or not 0 < BASE_SPEED < MAX_WHEEL_SPEED):
        raise ValueError('Check gains and speeds near the top of the script.')
    print('Keep Romi running at an idle menu, then close PuTTY before continuing.')
    with Serial(SERIAL_PORT, baudrate=BAUDRATE, timeout=SERIAL_TIMEOUT, write_timeout=5) as ser:
        ser.reset_input_buffer()
        ser.write(b'h')
        menu = read_menu(ser)
        if menu == 'line':
            ser.write(b'e')
            if read_menu(ser) != 'main':
                raise RuntimeError('Could not return to the main menu.')
        set_value(ser, 'p', 'Enter kp:', 'kp set to', WHEEL_KP)
        set_value(ser, 'i', 'Enter per-sample ki', 'Ki_sample set to', WHEEL_KI)
        ser.write(b'o')
        if read_menu(ser) != 'line':
            raise RuntimeError('Could not open the line menu.')
        set_value(ser, 'p', 'Enter kp for Line Sensing:', 'kp for Line Sensing set to', LINE_KP)
        set_value(ser, 's', 'Enter base speed for Line Sensing', 'Base speed set to', BASE_SPEED)
        set_value(ser, 'v', 'Enter verified maximum wheel speed', 'Wheel-speed limit set to', MAX_WHEEL_SPEED)
    print('\nSettings accepted. Romi is waiting in the line menu.')
    print('Disconnect USB without resetting or removing battery power, then press the blue button.')


if __name__ == '__main__':
    try:
        main()
    except (SerialException, TimeoutError, RuntimeError, ValueError, OSError) as error:
        raise SystemExit('Setup failed: ' + str(error)) from error
