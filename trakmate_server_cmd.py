import time
import sys
import paho.mqtt.client as mqtt

BROKER = "mqtt.igt-ev.com"
PORT = 1883
IMEI = "862755086403033"

# Topics according to TrakMate manual Section 3
CMD_TOPIC_1 = f"COMMAND/{IMEI}"
CMD_TOPIC_2 = f"revolt/command/{IMEI}"
RESP_TOPIC_1 = f"irasus/{IMEI}/#"
RESP_TOPIC_2 = f"revolt/#"

def on_connect(client, userdata, flags, rc, properties=None):
    print(f"[MQTT] Connected to {BROKER}:{PORT} (code: {rc})", flush=True)
    client.subscribe(RESP_TOPIC_1)
    client.subscribe(RESP_TOPIC_2)
    client.subscribe(f"COMMAND/{IMEI}/#")
    print(f"[MQTT] Subscribed to responses on {RESP_TOPIC_1} and {RESP_TOPIC_2}", flush=True)

def on_message(client, userdata, msg):
    payload = msg.payload.decode('utf-8', errors='replace')
    print(f"\n[RECEIVED from {msg.topic}]:", flush=True)
    print(payload, flush=True)

def main():
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_message = on_message

    print(f"Connecting to broker {BROKER}...", flush=True)
    client.connect(BROKER, PORT, 60)
    client.loop_start()
    time.sleep(2)

    cmd = sys.argv[1] if len(sys.argv) > 1 else "SHOW CONFIG"
    print(f"\n--> Sending command: '{cmd}' to topic '{CMD_TOPIC_1}'...", flush=True)
    client.publish(CMD_TOPIC_1, cmd)
    # Also publish to secondary topic in case revolt namespace is used
    client.publish(CMD_TOPIC_2, cmd)

    print("Waiting 10 seconds for response from TMD024...", flush=True)
    time.sleep(10)

    client.loop_stop()
    client.disconnect()
    print("\nDone.", flush=True)

if __name__ == "__main__":
    main()

