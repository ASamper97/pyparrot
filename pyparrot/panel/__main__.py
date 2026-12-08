"""
Panel de control visual del enjambre de Parrot Mambo.

    python -m pyparrot.panel              # drones reales por Bluetooth
    python -m pyparrot.panel --simulado   # 5 drones simulados, para practicar sin hardware

Abre http://127.0.0.1:8765 en el navegador. El servidor solo escucha en este ordenador.
Cerrar esta ventana aterriza y desconecta los drones.
"""
import argparse
import json
import os
import signal
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from urllib.parse import parse_qs, urlparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pyparrot.panel.controlador import Controlador

AQUI = os.path.dirname(os.path.abspath(__file__))


class Servidor(ThreadingHTTPServer):
    daemon_threads = True
    # En Windows, SO_REUSEADDR deja que DOS paneles escuchen en el mismo puerto y el navegador
    # puede acabar hablando con uno colgado. Allí se pide el puerto en exclusiva.
    allow_reuse_address = sys.platform != "win32"

    def server_bind(self):
        if sys.platform == "win32" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def estado_del_puerto(url):
    """'libre' si no hay nadie, 'vivo' si ya hay un panel que responde, 'colgado' si acepta y no responde."""
    try:
        urllib.request.urlopen(url + "/", timeout=3).read(64)
        return "vivo"
    except urllib.error.HTTPError:
        return "vivo"
    except (socket.timeout, TimeoutError):
        return "colgado"
    except urllib.error.URLError as e:
        if isinstance(e.reason, (socket.timeout, TimeoutError)):
            return "colgado"
        return "libre"
    except OSError:
        return "libre"


def sin_modo_seleccion_en_consola():
    """En Windows, un clic dentro de la ventana negra la pone en modo 'Seleccionar' y congela
    cualquier print() hasta pulsar Esc. Se desactiva para que el panel nunca se quede parado."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        k = ctypes.windll.kernel32
        h = k.GetStdHandle(-10)                      # STD_INPUT_HANDLE
        modo = ctypes.c_uint32()
        if k.GetConsoleMode(h, ctypes.byref(modo)):
            k.SetConsoleMode(h, (modo.value & ~0x0040) | 0x0080)   # sin QUICK_EDIT, con EXTENDED_FLAGS
    except Exception:
        pass


def crear_handler(ctl):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass  # sin ruido en la consola

        def _json(self, datos, codigo=200):
            cuerpo = json.dumps(datos, ensure_ascii=False).encode("utf-8")
            self.send_response(codigo)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(cuerpo)))
            self.end_headers()
            self.wfile.write(cuerpo)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(AQUI, "index.html"), "rb") as f:
                    cuerpo = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(cuerpo)))
                self.end_headers()
                self.wfile.write(cuerpo)
            elif self.path.startswith("/api/camara.mjpg"):
                self._mjpeg()
            elif self.path.startswith("/api/camara/fuentes"):
                self._json(ctl.camara_fuentes())
            elif self.path.startswith("/api/estado"):
                q = parse_qs(urlparse(self.path).query)
                try:
                    desde = int(q.get("desde", ["0"])[0])
                except ValueError:
                    desde = 0
                datos = ctl.estado(q.get("pagina", [None])[0])
                datos["log"] = ctl.log_desde(desde)
                self._json(datos)
            else:
                self._json({"ok": False, "error": "no encontrado"}, 404)

        def _mjpeg(self):
            """Vídeo de la cámara con las marcas, como MJPEG (lo muestra un <img> sin más)."""
            cam = ctl.camara
            if cam is None:
                return self._json({"ok": False, "error": "cámara no iniciada"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            n, sin_imagen = 0, 0
            try:
                while sin_imagen < 50:
                    n2, jpeg = cam.ultimo_jpeg(n, espera=0.2)
                    if jpeg is None or n2 == n:
                        sin_imagen += 1
                        continue
                    sin_imagen, n = 0, n2
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass

        def do_POST(self):
            # solo peticiones desde la propia página (evita que otra web abierta mande órdenes)
            origen = self.headers.get("Origin")
            if origen and not origen.startswith(("http://127.0.0.1:", "http://localhost:")):
                return self._json({"ok": False, "error": "origen no permitido"}, 403)
            try:
                largo = int(self.headers.get("Content-Length") or 0)
                p = json.loads(self.rfile.read(largo) or b"{}")
            except Exception:
                return self._json({"ok": False, "error": "petición no válida"}, 400)

            sel = p.get("drones") or []
            rutas = {
                "/api/buscar": lambda: ctl.buscar(int(p.get("segundos", 8))),
                "/api/conectar": lambda: ctl.conectar(sel),
                "/api/desconectar": lambda: ctl.desconectar(sel),
                "/api/comprobar": lambda: {"ok": True, "problemas": ctl.comprobar_despegue(sel)},
                "/api/despegar": lambda: ctl.despegar(sel, p.get("segundos")),
                "/api/aterrizar": lambda: ctl.aterrizar(sel or None) if not p.get("todos") else ctl.aterrizar(None),
                "/api/cortar_motores": lambda: ctl.cortar_motores(),
                "/api/girar": lambda: ctl.girar(sel, p.get("grados", 90)),
                "/api/calibrar": lambda: ctl.calibrar(sel),
                "/api/camara/iniciar": lambda: ctl.camara_iniciar(p.get("fuente")),
                "/api/camara/detener": lambda: ctl.camara_detener(),
                "/api/camara/foto": lambda: ctl.camara_foto(),
                "/api/camara/ajustes": lambda: ctl.camara_ajustes(p.get("lado_cm")),
                "/api/camara/orientacion": lambda: ctl.fijar_orientacion(),
                "/api/sujecion": lambda: ctl.poner_sujecion(p.get("activa"), p.get("fuerza")),
                "/api/prueba": lambda: ctl.prueba_respuesta(p.get("drones")),
                "/api/prueba/aplicar": lambda: ctl.aplicar_prueba(p.get("drones")),
                "/api/compensacion": lambda: ctl.ajustar_compensacion(p.get("address", ""), p.get("eje", ""),
                                                                    p.get("delta"), p.get("valor")),
                "/api/etiqueta": lambda: ctl.poner_etiqueta(p.get("address", ""), p.get("etiqueta", "")),
            }
            accion = rutas.get(self.path)
            if accion is None:
                return self._json({"ok": False, "error": "no encontrado"}, 404)
            try:
                self._json(accion())
            except Exception as e:
                self._json({"ok": False, "error": str(e)}, 500)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Panel de control del enjambre de Parrot Mambo")
    ap.add_argument("--simulado", action="store_true", help="usar 5 drones simulados en lugar del Bluetooth")
    ap.add_argument("--puerto", type=int, default=8765)
    ap.add_argument("--bateria-minima", type=int, default=20)
    ap.add_argument("--no-abrir", action="store_true", help="no abrir el navegador automáticamente")
    args = ap.parse_args()

    sin_modo_seleccion_en_consola()
    url = "http://127.0.0.1:%d" % args.puerto
    hay = estado_del_puerto(url)
    if hay == "vivo":
        print("Ya hay un panel funcionando en %s: se abre en el navegador." % url)
        print("(Si quieres reiniciarlo, cierra primero su ventana negra.)", flush=True)
        if not args.no_abrir:
            webbrowser.open(url)
        return 0
    if hay == "colgado":
        print("Hay un panel anterior COLGADO ocupando %s." % url)
        print("Ciérralo así: Ctrl+Mayús+Esc (Administrador de tareas), busca 'Python',")
        print("selecciónalo y pulsa 'Finalizar tarea'. Luego vuelve a abrir 4_panel.bat.", flush=True)
        return 1

    if args.simulado:
        from pyparrot.panel import simulador
        simulador.activar(5)

    ctl = Controlador(bateria_minima=args.bateria_minima, simulado=args.simulado,
                      archivo_etiquetas="drones_simulados.json" if args.simulado else "drones.json")
    try:
        servidor = Servidor(("127.0.0.1", args.puerto), crear_handler(ctl))
    except OSError as e:
        print("No se puede usar %s: %s" % (url, e))
        print("Probablemente hay otro panel abierto. Cierra todas las ventanas negras del panel; si sigue,")
        print("Ctrl+Mayús+Esc, busca 'Python' y pulsa 'Finalizar tarea'. Luego vuelve a abrir 4_panel.bat.", flush=True)
        ctl.cerrar()
        return 1

    print("=" * 60)
    print(" Panel del enjambre %s" % ("(SIMULADO)" if args.simulado else "(drones reales)"))
    print(" Abierto en: %s" % url)
    print(" Para cerrar: cierra esta ventana o pulsa Ctrl+C")
    print(" Al cerrar, los drones en vuelo aterrizan y se desconectan.")
    print("=" * 60, flush=True)

    def abrir_si_hace_falta():
        # las pestañas que ya estaban abiertas se reconectan solas en un par de segundos:
        # si alguna lo hace, no se abre otra (dos pestañas confunden la vigilancia)
        time.sleep(2.5)
        if ctl.paginas_activas() > 0:
            ctl.log("info", "Ya había una pestaña del panel abierta: se usa esa")
            print(" Ya había una pestaña del panel abierta en el navegador: se usa esa.", flush=True)
        else:
            webbrowser.open(url)

    if not args.no_abrir:
        threading.Thread(target=abrir_si_hace_falta, daemon=True).start()

    def parar(*_):
        raise KeyboardInterrupt

    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, parar)   # cierre de la ventana de consola en Windows

    try:
        servidor.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        print("\nCerrando: aterrizando y desconectando drones...", flush=True)
        ctl.cerrar()
        servidor.server_close()
        print("Panel cerrado.")


if __name__ == "__main__":
    sys.exit(main())
