import csv
import struct
import time
import serial

CMD_MAP = {
    "NONE": 0,
    "BAD_CRC": 1,
    "SPI_BURST": 2,
    "I2C_PROBE": 3,
    "BACKPRESSURE": 4,
    "HARDFAULT": 5,
}

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

def build_frame(seq: int, sample_i16: int, fault_cmd: str) -> bytes:
    cmd_id = CMD_MAP[fault_cmd.strip().upper()]
    payload = struct.pack("<HhB", seq, sample_i16, cmd_id)
    crc = crc16_ccitt(payload)
    if cmd_id == CMD_MAP["BAD_CRC"]:
        crc ^= 0xFFFF
    return b"\xA5\x5A" + payload + struct.pack("<H", crc)

def main():
    ack_total = 0
    nack_counts = {"CRC": 0, "QUEUE_FULL": 0, "OTHER": 0}

    with serial.Serial("COM7", 115200, timeout=0.5) as ser:
        time.sleep(0.2)
        ser.reset_input_buffer()

        ser.write(b"stream_on\r\n")
        print("MCU:", ser.readline().decode(errors="ignore").strip())

        with open("replay.csv", newline="", encoding="utf-8-sig") as f:
            sample_text = f.read(1024)
            f.seek(0)
            sep = ";" if ";" in sample_text.splitlines()[0] else ","
            for row in csv.DictReader(f, delimiter=sep):
                seq = int(row["seq"].strip())
                sample = int(row["sample_i16"].strip())
                fault_cmd = row["fault_cmd"].strip()
                frame = build_frame(seq, sample, fault_cmd)

                while True:
                    ser.write(frame)
                    resp = ser.readline().decode(errors="ignore").strip()
                    print(f"TX seq={seq:02d} ({fault_cmd:12s}) -> {resp}")

                    if resp.startswith("ACK"):
                        ack_total += 1
                        break
                    elif "QUEUE_FULL" in resp:
                        nack_counts["QUEUE_FULL"] += 1
                        time.sleep(0.05)
                    elif "CRC" in resp:
                        nack_counts["CRC"] += 1
                        break
                    else:
                        nack_counts["OTHER"] += 1
                        break

        time.sleep(0.3)
        ser.write(b"status\r\n")
        status_line = ser.readline().decode(errors="ignore").strip()

    print("\n=== RAPORT FINAL REPLAY ===")
    print(f"ACK total       : {ack_total}")
    print(f"NACK CRC        : {nack_counts['CRC']}")
    print(f"NACK QUEUE_FULL : {nack_counts['QUEUE_FULL']}")
    print(f"MCU status      : {status_line}")

if __name__ == "__main__":
    main()
