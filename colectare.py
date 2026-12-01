# Colectare date pentru ML: asculta MQTT si scrie un CSV cu o eticheta fixa.
# Folosire:  python3 colectare.py viraj_stanga
import sys, os, json, time, csv
import paho.mqtt.client as mqtt

ETICHETE = ["oprit", "drept", "accelerare", "franare",
            "viraj_stanga", "viraj_dreapta", "soc", "liber"]
CAMPURI = ["ax", "ay", "az", "gx", "gy", "gz", "vL", "vR", "kmh",
           "tempObj", "tempAmbient", "cmdL", "cmdR"]

if len(sys.argv) != 2 or sys.argv[1] not in ETICHETE:
    print("Folosire: python3 colectare.py <eticheta>")
    print("Etichete posibile:", ", ".join(ETICHETE))
    sys.exit(1)

eticheta = sys.argv[1]
os.makedirs("date", exist_ok=True)
nume_fisier = f"date/{eticheta}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
fisier = open(nume_fisier, "w", newline="")
scriitor = csv.writer(fisier)
scriitor.writerow(["t", "eticheta"] + CAMPURI)
numar = 0

def la_conectare(client, userdata, flags, rc, properties=None):
    client.subscribe("masina/telemetrie")
    print(f"Inregistrez '{eticheta}' in {nume_fisier}. Opreste cu Ctrl+C.")

def la_mesaj(client, userdata, msg):
    global numar
    d = json.loads(msg.payload)
    scriitor.writerow([round(time.time(), 3), eticheta] + [d.get(k, 0) for k in CAMPURI])
    numar += 1
    if numar % 50 == 0:          # la fiecare ~5 secunde
        fisier.flush()
        print(f"  {numar} esantioane ({numar / 10:.0f} s)")

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_connect = la_conectare
client.on_message = la_mesaj
client.connect("localhost", 1883)
try:
    client.loop_forever()
except KeyboardInterrupt:
    pass
fisier.close()
print(f"Gata: {numar} esantioane salvate in {nume_fisier}")
