#!/usr/bin/env python3
"""Read electrical conductivity measurements from a BT785 stick."""

import argparse
import time

from bt785 import (
    RSP_DP_REPORT,
    BleakBleClient,
    CommandHandler,
    DpData,
    DpType,
    PacketHandler,
)
from databus import DataBusClient


def handle_frame(cmd, raw_data, measurement, client):
    """Cache sensor values and publish each EC update."""
    if cmd != RSP_DP_REPORT:
        return
    dpdata = DpData.parse(raw_data)
    if not dpdata:
        return

    if dpdata.dp_id == DpType.EC.dpid:
        measurement["conductivity"] = DpType.EC.scale * dpdata.int_value()
    elif dpdata.dp_id == DpType.TEMPERATURE_C.dpid:
        measurement["temperature"] = round(DpType.TEMPERATURE_C.scale * dpdata.int_value(), 1)
    else:
        return

    if dpdata.dp_id == DpType.EC.dpid:
        print(measurement)
        client.publish(measurement.copy())


def main():
    """Connect to the BT785, pair it, and publish EC measurements."""
    parser = argparse.ArgumentParser(
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    DataBusClient.add_arguments(parser)
    parser.add_argument("-d", "--device", help="The BT785 Bluetooth address", default="DC:23:4F:69:6D:E7")
    parser.add_argument("-u", "--uuid", help="The BT785 UUID", default="ebc1a468b06623eb")
    parser.add_argument("-k", "--key", help="The BT785 local key", default="<z)o}Ezmuw01.TxQ")
    args = parser.parse_args()

    login_key = args.key.encode("utf-8")[:6]
    client = DataBusClient(args.broker, "ec", args.device)
    client.start()

    while True:
        bleclient = None
        try:
            bleclient = BleakBleClient(args.device)
            packet_handler = PacketHandler(bleclient, login_key)
            command_handler = CommandHandler(packet_handler)
            measurement = {}

            def frame_handler(cmd, raw_data, measurement=measurement, client=client):
                handle_frame(cmd, raw_data, measurement, client)

            command_handler.subscribe(frame_handler)
            bleclient.connect()
            device_info = command_handler.request_device_info()
            if device_info:
                command_handler.pair(args.uuid, login_key, device_info.devid)
                command_handler.send_time(time.time())
            print("Connected to BT785; waiting for EC measurements")
            while bleclient.is_connected():
                time.sleep(1)
            print("BT785 disconnected; reconnecting")
        except KeyboardInterrupt:
            break
        except Exception as exc:  # noqa: BLE001
            print(f"BT785 error: {exc}; retrying in 5 seconds")
        finally:
            if bleclient:
                bleclient.disconnect()
        time.sleep(5)

    client.stop()


if __name__ == "__main__":
    main()
