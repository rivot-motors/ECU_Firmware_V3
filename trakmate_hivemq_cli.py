import sys
import time
import paho.mqtt.client as mqtt

BROKER = "broker.hivemq.com"
PORT = 1883
IMEI = "862755086403033"

CMD_TOPIC = f"rivot/{IMEI}/command"
RESP_TOPIC = f"rivot/{IMEI}/resp"
DATA_TOPIC = f"rivot/{IMEI}/data"

def on_connect(client, userdata, flags, rc, properties=None):
    print(f"[MQTT] Connected to {BROKER}:{PORT} (code: {rc})", flush=True)
    client.subscribe(f"rivot/{IMEI}/#")
    print(f"[MQTT] Subscribed to rivot/{IMEI}/#", flush=True)

def on_message(client, userdata, msg):
    payload = msg.payload.decode('utf-8', errors='replace')
    print(f"\n<<< [{msg.topic}]:", flush=True)
    print(f"    {payload}", flush=True)

def main():
    if len(sys.argv) < 2:
        print("Usage: python trakmate_hivemq_cli.py \"COMMAND\" [wait_seconds]")
        return

    cmd = sys.argv[1]
    wait_time = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_message = on_message

    print(f"Connecting to {BROKER}:{PORT}...", flush=True)
    client.connect(BROKER, PORT, 60)
    client.loop_start()
    time.sleep(1.5)

    print(f"\n>>> Publishing command: '{cmd}' to '{CMD_TOPIC}'...", flush=True)
    client.publish(CMD_TOPIC, cmd)

    start = time.time()
    while time.time() - start < wait_time:
        time.sleep(0.2)

    client.loop_stop()
    client.disconnect()
    print("\n--- Done ---", flush=True)

if __name__ == "__main__":
    main()

