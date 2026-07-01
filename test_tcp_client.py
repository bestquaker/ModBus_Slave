"""
Minimaler Modbus-TCP-Test-Client (umgeht Node-RED komplett)
=============================================================
Testet direkt, ob der Moxa auf 192.168.178.5:502 als Modbus-TCP-Server
antwortet -- unabhaengig davon, was Node-RED tut. So laesst sich klaeren,
ob das Problem an Node-RED liegt oder am Moxa/TCP.

Voraussetzung: pymodbus ist bereits installiert (gleiche Umgebung wie
modbus_simulator.py).

Start:
    python test_tcp_client.py
"""
from pymodbus.client import ModbusTcpClient

HOST = "192.168.178.5"
PORT = 1502
UNIT_ID = 1
ADDRESS = 2
COUNT = 1

client = ModbusTcpClient(HOST, port=PORT, timeout=3)

print(f"Verbinde zu {HOST}:{PORT} ...")
if not client.connect():
    print("FEHLER: TCP-Verbindung zum Moxa konnte nicht aufgebaut werden.")
    print("-> Moxa nicht erreichbar, falscher Port, oder TCP-Server auf dem")
    print("   Moxa ist nicht aktiv (z.B. weil Port1 im falschen Modus laeuft).")
    raise SystemExit(1)

print("TCP-Verbindung steht. Sende Read-Holding-Registers-Anfrage...")

try:
    result = client.read_holding_registers(address=ADDRESS, count=COUNT, slave=UNIT_ID)
except TypeError:
    # Aeltere/neuere pymodbus-Versionen erwarten ggf. "unit" statt "slave"
    result = client.read_holding_registers(address=ADDRESS, count=COUNT, unit=UNIT_ID)

if result.isError():
    print(f"FEHLER in der Modbus-Antwort: {result}")
else:
    print(f"ERFOLG: Register {ADDRESS} = {result.registers}")

client.close()
