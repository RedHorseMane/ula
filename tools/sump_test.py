
import serial
import time
from collections import Counter

PORT = "/dev/cu.usbmodem_ula_1"
BAUD = 115200
SAMPLES =1600
TIMEOUT = 5
SWAP_SAMPLE_PAIRS = False

with serial.Serial(PORT, BAUD, timeout=0.1) as ser:

    time.sleep(0.5)

    def send(*values):
        ser.write(bytes(values))
        ser.flush()
        time.sleep(0.02)

    # Reset and identify
    send(0, 0, 0, 0, 0)
    ser.reset_input_buffer()

    send(0x02)
    time.sleep(0.2)

    device_id = ser.read(4)
    print("Device ID:", device_id.decode(errors="replace"))

    if device_id != b"1ALS":
        raise RuntimeError("Unexpected device ID")

    # Trigger configuration
    send(0xC0, 0, 0, 0, 0)
    send(0xC1, 0, 0, 0, 0)
    send(0xC2, 0, 0, 0, 8)

    # Sample rate: 100 kHz
    send(0x80, 0xE7, 0x03, 0, 0)

    # Calculate SUMP acquisition length
    count = SAMPLES // 4 - 1
    lo = count & 0xFF
    hi = (count >> 8) & 0xFF

    print("Requested samples:", SAMPLES)
    print("SUMP count:", count)
    print("SUMP command:", bytes(
        [0x81, lo, hi, lo, hi]
    ).hex(" ").upper())

    send(0x81, lo, hi, lo, hi)

    # Channel configuration
    send(0x82, 0x32, 0, 0, 0)

    ser.reset_input_buffer()

    # Start acquisition
    send(0x01)

    data = bytearray()
    start = time.monotonic()

    while time.monotonic() - start < TIMEOUT:
        data.extend(ser.read(4096))

    print("Expected bytes:", SAMPLES * 2)
    print("Bytes received:", len(data))
    print("Equivalent 16-bit samples:", len(data) // 2)
    print(f"Completeness: {len(data)/(SAMPLES*2):.2%}")

    print("First 32 bytes:")
    print(data[:32].hex(" ").upper())

    # Interpret received samples
    samples = [
        int.from_bytes(data[i:i+2], "little")
        for i in range(0, len(data)-1, 2)
    ]

    # Preserve the original acquisition data
    raw_samples = samples.copy()

    print("\nSample values:")
    for value, count in sorted(Counter(samples).items()):
        print(f"0x{value:04X}: {count}")

    # Experimental correction: swap adjacent samples
    if SWAP_SAMPLE_PAIRS:
        for i in range(0, len(samples) - 1, 2):
            samples[i], samples[i + 1] = samples[i + 1], samples[i]

    gpio3 = [(value >> 3) & 1 for value in samples]

    if gpio3:
        print(f"\nGPIO 3 high: {sum(gpio3)} samples")
        print(f"GPIO 3 low: {len(gpio3)-sum(gpio3)} samples")
        print(f"Duty cycle: {sum(gpio3)/len(gpio3):.2%}")

    transitions = [
        i for i in range(1, len(gpio3))
        if gpio3[i] != gpio3[i - 1]
    ]

    intervals = [
        b - a for a, b in zip(transitions, transitions[1:])
    ]

    print("\nTiming analysis:")
    print("Transitions:", len(transitions))
    print("Half-periods in samples:", intervals)

    if intervals:
        average = sum(intervals) / len(intervals)
        frequency = 100_000 / (2 * average)

        print(f"Average half-period: {average:.2f} samples")
        print(f"Measured frequency: {frequency:.2f} Hz")

    print("\nTransition positions:")
    print(transitions)

    print("\nFirst 40 corrected samples:")
    print("".join(str(v) for v in gpio3[:40]))

    print("\nLast 80 corrected samples:")
    print("".join(str(v) for v in gpio3[-80:]))

    print("\nBuffer boundary analysis:")
    print("Index   Raw   Corrected")

    for i in range(len(samples) - 16, len(samples)):
        raw = (raw_samples[i] >> 3) & 1
        corrected = (samples[i] >> 3) & 1
        print(f"{i:5d}   {raw:3d}   {corrected:9d}")
