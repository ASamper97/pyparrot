"""
Diagnóstico de conexión Bluetooth con un Parrot Mambo (sobre todo para Windows).

    python -m pyparrot.scripts.diagnostico_ble [DIRECCION]

Prueba varias formas de conectar y guarda todo en diagnostico_bluetooth.log.
No hace despegar el dron: solo conecta, cuenta los servicios y desconecta.
"""
import asyncio
import platform
import sys
import time
import traceback

from bleak import BleakClient, BleakScanner

LOG = open("diagnostico_bluetooth.log", "w", encoding="utf-8")


def p(*args):
    texto = " ".join(str(a) for a in args)
    print(texto, flush=True)
    LOG.write(texto + "\n")
    LOG.flush()


def adv_info(device, adv):
    info = {"address": device.address, "name": adv.local_name or device.name, "rssi": adv.rssi}
    raw = getattr(device, "details", None)
    for part in ("adv", "scan"):
        args = getattr(raw, part, None)
        if args is None:
            continue
        for campo in ("bluetooth_address_type", "advertisement_type", "is_connectable", "is_scannable",
                      "is_directed", "is_scan_response"):
            try:
                info["%s.%s" % (part, campo)] = getattr(args, campo)
            except Exception:
                pass
    return info


async def probar_conexion(titulo, crear_cliente, timeout=20):
    p("\n--- %s" % titulo)
    t0 = time.monotonic()
    client = None
    try:
        client = crear_cliente()
        await asyncio.wait_for(client.connect(), timeout)
        n_serv = len(list(client.services))
        n_char = sum(len(s.characteristics) for s in client.services)
        p("OK: conectado en %.1f s, %d servicios, %d caracteristicas" % (time.monotonic() - t0, n_serv, n_char))
        for s in client.services:
            p("   servicio", s.uuid)
        return True
    except Exception as e:
        p("FALLO tras %.1f s: %s: %s" % (time.monotonic() - t0, type(e).__name__, e))
        return False
    finally:
        if client is not None:
            try:
                await client.disconnect()
            except Exception:
                pass
        await asyncio.sleep(2)


async def emparejados():
    if sys.platform != "win32":
        return
    try:
        from winrt.windows.devices.bluetooth import BluetoothLEDevice
        from winrt.windows.devices.enumeration import DeviceInformation
        sel = BluetoothLEDevice.get_device_selector_from_pairing_state(True)
        lista = await DeviceInformation.find_all_async(sel)
        p("\nDispositivos BLE emparejados en Windows: %d" % lista.size)
        for i in range(lista.size):
            d = lista.get_at(i)
            p("   -", d.name, "|", d.id)
    except Exception as e:
        p("\nNo se pudo listar los emparejados: %s" % e)


async def main():
    p("==== Diagnostico BLE %s ====" % time.strftime("%Y-%m-%d %H:%M:%S"))
    p("Sistema:", platform.platform(), "| Python", sys.version.split()[0])
    try:
        import bleak
        from importlib.metadata import version
        p("bleak", version("bleak"))
    except Exception:
        pass

    await emparejados()

    direccion = sys.argv[1] if len(sys.argv) > 1 else None
    p("\n[1] Buscando Mambo durante 10 s...")
    vistos = {}

    def cb(device, adv):
        nombre = adv.local_name or device.name or ""
        if ("Mambo" in nombre or "Swing" in nombre) or (direccion and device.address.upper() == direccion.upper()):
            primera = device.address not in vistos
            vistos[device.address] = (device, adv)
            if primera:
                p("   visto:", adv_info(device, adv))

    async with BleakScanner(cb):
        await asyncio.sleep(10)

    if not vistos:
        p("NO se ha visto ningun Mambo. Encendido, cerca y sin conectar al movil?")
        return
    if direccion is None:
        direccion = max(vistos.items(), key=lambda kv: kv[1][1].rssi)[0]
    device = vistos.get(direccion, (None,))[0]
    p("\nDireccion a probar:", direccion)

    resultados = {}
    resultados["A_direccion_texto"] = await probar_conexion(
        "[A] BleakClient con la direccion en texto (bleak busca solo)",
        lambda: BleakClient(direccion, timeout=20))
    if device is not None:
        resultados["B_device_random"] = await probar_conexion(
            "[B] BleakClient con el dispositivo encontrado, direccion aleatoria",
            lambda: BleakClient(device, winrt={"address_type": "random"}))
        resultados["C_device_sin_tipo"] = await probar_conexion(
            "[C] BleakClient con el dispositivo encontrado, sin tipo",
            lambda: BleakClient(device))

    # D: conectar mientras el escaner sigue activo
    p("\n--- [D] Conectar con el escaner todavia activo")
    encontrado = asyncio.Event()
    holder = {}

    def cb2(dev, adv):
        if dev.address.upper() == direccion.upper():
            holder["dev"] = dev
            encontrado.set()

    scanner = BleakScanner(cb2)
    await scanner.start()
    try:
        await asyncio.wait_for(encontrado.wait(), 15)
        resultados["D_escaner_activo"] = await probar_conexion(
            "[D] (conectando)", lambda: BleakClient(holder["dev"], winrt={"address_type": "random"}))
    except asyncio.TimeoutError:
        p("FALLO: no se volvio a ver el dron en 15 s")
        resultados["D_escaner_activo"] = False
    finally:
        try:
            await scanner.stop()
        except Exception:
            pass

    p("\n==== RESUMEN ====")
    for k, v in resultados.items():
        p("  %-22s %s" % (k, "OK" if v else "FALLO"))


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except Exception:
        p("ERROR inesperado:\n" + traceback.format_exc())
    LOG.close()
