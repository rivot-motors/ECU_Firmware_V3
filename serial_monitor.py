
import sys
import time
import serial
from datetime import datetime

# Ensure Windows terminal doesn't crash on non-ASCII characters
if sys.stdout.encoding != 'utf-8':
    try:
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    except Exception:
        pass

PORT = 'COM8'
BAUD = 115200
LOG_FILE = 'serial_monitor_log.txt'

def main():
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Connecting to {PORT} at {BAUD} baud...", flush=True)
    try:
        ser = serial.Serial()
        ser.port = PORT
        ser.baudrate = BAUD
        ser.timeout = 0.05
        ser.dtr = False
        ser.rts = False
        ser.open()
    except Exception as e:
        print(f"Error opening {PORT}: {e}", flush=True)
        return

    print(f"[{datetime.now().strftime('%H:%M:%S')}] CONNECTED to {PORT}!")
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Live logs below. All output automatically saved to: {LOG_FILE}\n", flush=True)

    with open(LOG_FILE, 'a', encoding='utf-8', errors='replace') as log_f:
        log_f.write(f"\n=======================================================\n")
        log_f.write(f"  SESSION STARTED: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        log_f.write(f"=======================================================\n")
        log_f.flush()
        
        raw_buffer = bytearray()
        noise_bytes = 0
        last_report = time.time()

        try:
            while True:
                
                chunk = ser.read(512)
                if chunk:
                    for b in chunk:
                        if b == 0xFF:
                            noise_bytes += 1
                        else:
                            if noise_bytes > 0:
                                t_str = datetime.now().strftime('%H:%M:%S')
                                msg = f"[{t_str}] <NOISE: {noise_bytes} x 0xFF bytes suppressed>"
                                print(msg, flush=True)
                                log_f.write(msg + "\n")
                                log_f.flush()
                                noise_bytes = 0
                            
                            raw_buffer.append(b)
                            if b == 10:  # '\n'
                                try:
                                    line_str = raw_buffer.decode('utf-8', errors='replace').rstrip('\r\n')
                                    if line_str.strip():
                                        t_str = datetime.now().strftime('%H:%M:%S')
                                        out = f"[{t_str}] {line_str}"
                                        print(out, flush=True)
                                        log_f.write(out + "\n")
                                        log_f.flush()
                                except Exception:
                                    pass
                                raw_buffer.clear()

                if noise_bytes > 300 and (time.time() - last_report) > 3.0:
                    t_str = datetime.now().strftime('%H:%M:%S')
                    msg = f"[{t_str}] <NOISE: {noise_bytes} x 0xFF bytes suppressed>"
                    print(msg, flush=True)
                    log_f.write(msg + "\n")
                    log_f.flush()
                    noise_bytes = 0
                    last_report = time.time()

        except KeyboardInterrupt:
            print(f"\n[{datetime.now().strftime('%H:%M:%S')}] Stopped by user.", flush=True)
        finally:
            ser.close()

if __name__ == '__main__':
    main()
