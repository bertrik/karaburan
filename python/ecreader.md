# BT785 electrical conductivity reader

`ecreader.py` connects to a BT785 electrical conductivity stick over Bluetooth
Low Energy. It uses the local protocol implementation in `bt785.py`, pairs with
the stick, and publishes measurements through the project's MQTT data bus.

## Setup

Create the Python virtual environment and install the dependencies from
[`requirements.txt`](requirements.txt):

```bash
cd python
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

The host needs Bluetooth LE support and permission to access its Bluetooth
adapter. The computer running the reader and the BT785 must be in Bluetooth
range. Make sure MQTT is available at the broker address passed to the script.

## Run

Run the reader with the default BT785 address and MQTT broker on localhost:

```bash
cd python
.venv/bin/python ecreader.py
```

Set the stick address, its pairing UUID, local key, and MQTT broker as needed:

```bash
.venv/bin/python ecreader.py \
  --device DC:23:4F:69:6D:E7 \
  --uuid ebc1a468b06623eb \
  --key '<z)o}Ezmuw01.TxQ' \
  --broker mqtt.example.org
```

The device address, UUID, and key have defaults in the command-line help. The
key can also be supplied with `--key`; the script uses its first six bytes as
the BT785 login key.

## Published measurements

The reader caches the latest Celsius temperature and publishes when a new EC
value arrives. The `ec` sensor measurement contains `conductivity` in µS/cm and,
after the first temperature update, `temperature` in °C. The sensor ID is the
BT785 Bluetooth address. If the Bluetooth connection drops, the reader retries
after five seconds.

The reader can be included in the systemd services managed by `install.py`.
