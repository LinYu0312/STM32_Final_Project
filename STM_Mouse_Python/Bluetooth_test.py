import serial
import time

ser = serial.Serial(
    'COM3',
    9600,
    timeout=2,
    write_timeout=2
)

print("COM Port Opened", flush=True)

time.sleep(2)

tx = b'1234567890\r\n'

while True:
    print("準備傳送...", flush=True)

    try:
        n = ser.write(tx)
        print("已傳送:", n, "Bytes")

        print("等待接收...")
        rx = ser.read(len(tx))

        print("接收:", repr(rx))

        if rx == tx:
            print("PASS")
        else:
            print("FAIL")

    except serial.SerialTimeoutException:
        print("傳送逾時")

    print("--------------------")
    time.sleep(1)