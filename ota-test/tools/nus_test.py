# BLE NUS test client for the ota-test C3: pairs with the pin from c3-sw/secrets.rs (through a
# BlueZ Agent1 that answers RequestPasskey), subscribes to TX, sends ToC3 frames, prints
# FromC3 notifications, then checks that Ping and Info were answered.
#
# Usage: nus_test.py <c3-sw/secrets.rs> [seconds] [frame ...]
#   frame: a postcard ToC3 message in hex (e.g. 0103026869 = Command(Print("hi"))), or
#   @file with its raw bytes; each is sent COBS-framed before Ping and Info.
# Needs bleak (pip install bleak, e.g. in a venv) and BlueZ on the system D-Bus. In a sandbox
# without /var/run: DBUS_SYSTEM_BUS_ADDRESS=unix:path=/run/dbus/system_bus_socket.
import asyncio, re, sys
from bleak import BleakClient, BleakScanner
from dbus_fast.aio import MessageBus
from dbus_fast.service import ServiceInterface, method
from dbus_fast import BusType

RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
PIN = int(re.search(r"BLE_PIN: u32 = (\d+)", open(sys.argv[1]).read()).group(1))
SECONDS = float(sys.argv[2]) if len(sys.argv) > 2 else 4


class Agent(ServiceInterface):
    def __init__(self):
        super().__init__("org.bluez.Agent1")
        self.asked = 0

    @method()
    def Release(self): pass

    @method()
    def RequestPasskey(self, device: "o") -> "u":
        self.asked += 1
        print("[agent] passkey requested, answering with the pin")
        return PIN

    @method()
    def DisplayPasskey(self, device: "o", passkey: "u", entered: "q"): pass

    @method()
    def RequestConfirmation(self, device: "o", passkey: "u"):
        print("[agent] confirmation requested (numeric comparison: unexpected)")

    @method()
    def RequestAuthorization(self, device: "o"): pass

    @method()
    def AuthorizeService(self, device: "o", uuid: "s"): pass

    @method()
    def Cancel(self): print("[agent] cancel")


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0:
            out += bytes([len(block) + 1]) + block; block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out += bytes([255]) + block; block = bytearray()
    out += bytes([len(block) + 1]) + block
    return bytes(out)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]; i += 1
        out += data[i:i + code - 1]; i += code - 1
        if code < 255 and i < len(data):
            out.append(0)
    return bytes(out)


def frame(msg):
    return b"\x00" + cobs_encode(msg) + b"\x00"


def varint(b, i):
    v, s = 0, 0
    while True:
        x = b[i]; i += 1; v |= (x & 0x7F) << s; s += 7
        if x < 0x80:
            return v, i


def describe(msg):
    # FromC3: 0 Ota, 1 Notification(str), 2 P4(FromP4: 0 Ota, 1 Notification)
    if msg and msg[0] == 1:
        n, i = varint(msg, 1); return "[c3] " + msg[i:i + n].decode(errors="replace")
    if len(msg) > 1 and msg[0] == 2 and msg[1] == 1:
        n, i = varint(msg, 2); return "[p4] " + msg[i:i + n].decode(errors="replace")
    return "[frame] " + msg.hex()


async def main():
    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    agent = Agent()
    bus.export("/ota/agent", agent)
    intro = await bus.introspect("org.bluez", "/org/bluez")
    mgr = bus.get_proxy_object("org.bluez", "/org/bluez", intro).get_interface("org.bluez.AgentManager1")
    await mgr.call_register_agent("/ota/agent", "KeyboardOnly")
    await mgr.call_request_default_agent("/ota/agent")

    dev = await BleakScanner.find_device_by_name("ota-c3", timeout=15)
    if dev is None:
        print("ota-c3 not found"); return 1
    print("found", dev.address)
    # A stale BlueZ bond would be used instead of pairing: the C3 keeps none.
    try:
        aintro = await bus.introspect("org.bluez", "/org/bluez/hci0")
        adapter = bus.get_proxy_object("org.bluez", "/org/bluez/hci0", aintro).get_interface("org.bluez.Adapter1")
        await adapter.call_remove_device("/org/bluez/hci0/dev_" + dev.address.replace(":", "_"))
        dev = await BleakScanner.find_device_by_name("ota-c3", timeout=15)
    except Exception:
        pass

    buf = bytearray()
    lines = []

    def on_tx(_, data):
        nonlocal buf
        buf += data
        while b"\x00" in buf:
            i = buf.index(b"\x00"); f = bytes(buf[:i]); del buf[:i + 1]
            if f:
                line = describe(cobs_decode(f)); lines.append(line); print(line)

    async with BleakClient(dev, timeout=20) as client:
        print("connected, mtu", client.mtu_size)
        await client.pair()
        print("paired (agent asked %d time(s))" % agent.asked)
        await client.start_notify(TX, on_tx)
        for extra in sys.argv[3:]:
            data = open(extra[1:], "rb").read() if extra.startswith("@") else bytes.fromhex(extra)
            f = frame(data)
            # Split at the ATT MTU: the C3 does not take long (queued) writes.
            step = max(20, client.mtu_size - 3)
            for i in range(0, len(f), step):
                await client.write_gatt_char(RX, f[i:i + step], response=True)
        await client.write_gatt_char(RX, frame(bytes([1, 0])), response=True)  # Command(Ping)
        await client.write_gatt_char(RX, frame(bytes([1, 1])), response=True)  # Command(Info)
        await asyncio.sleep(SECONDS)
    ok = any("pong" in l for l in lines) and any("via Ble" in l for l in lines)
    print("RESULT", "ok" if ok else "FAILED")
    return 0 if ok else 1


sys.exit(asyncio.run(main()))
