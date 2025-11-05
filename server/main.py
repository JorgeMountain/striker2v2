from __future__ import annotations
import argparse
import socket
import threading
import sys
from contextlib import closing
from flask import Flask, render_template, request
from flask_socketio import SocketIO, emit

# ------------------ Configuración ------------------
app = Flask(__name__, static_url_path="/static", static_folder="static", template_folder="templates")
socketio = SocketIO(app)

# ------------------ Servidor TCP ------------------
class CommandServer:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self._clients: set[socket.socket] = set()
        self._clients_lock = threading.Lock()
        self._stop_event = threading.Event()

    def start(self):
        threading.Thread(target=self._tcp_loop, daemon=True).start()

    def _tcp_loop(self):
        with closing(socket.socket(socket.AF_INET, socket.SOCK_STREAM)) as srv_sock:
            srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv_sock.bind((self.host, self.port))
            srv_sock.listen(1)
            print(f"🚀 Servidor TCP escuchando en {self.host}:{self.port}")
            while not self._stop_event.is_set():
                conn, addr = srv_sock.accept()
                print(f"[+] ESP32 conectada desde {addr[0]}:{addr[1]}")
                with self._clients_lock:
                    self._clients.add(conn)
                threading.Thread(target=self._handle_client, args=(conn, addr), daemon=True).start()

    def _handle_client(self, conn: socket.socket, addr: tuple[str, int]):
        with closing(conn):
            try:
                while not self._stop_event.is_set():
                    data = conn.recv(128)
                    if not data:
                        break
                    msg = data.decode(errors="ignore").strip()
                    if msg:
                        print(f"[{addr[0]}] {msg}")
                        socketio.emit("log", f"{addr[0]} → {msg}")
            finally:
                with self._clients_lock:
                    self._clients.discard(conn)
                print(f"[-] ESP32 desconectada {addr[0]}:{addr[1]}")

    def broadcast(self, message: str):
        payload = (message.strip() + "\n").encode("ascii", errors="ignore")
        stale = []
        with self._clients_lock:
            for c in self._clients:
                try:
                    c.sendall(payload)
                except OSError:
                    stale.append(c)
            for s in stale:
                self._clients.discard(s)
        if stale:
            print(f"Conexiones eliminadas: {len(stale)}")

# ------------------ Web frontend ------------------
@app.route("/")
def index():
    return render_template("index.html")

@socketio.on("command")
def handle_command(cmd):
    print(f"[WEB] {cmd}")
    server.broadcast(cmd)
    emit("log", f"PC → {cmd}", broadcast=True)

# ------------------ Main ------------------
def parse_args():
    parser = argparse.ArgumentParser(description="Servidor de órdenes para la ESP32-S3 con frontend web")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9000)
    parser.add_argument("--webport", type=int, default=5000)
    return parser.parse_args()

if __name__ == "__main__":
    args = parse_args()
    server = CommandServer(args.host, args.port)
    server.start()
    print(f"🌍 Interfaz web en http://localhost:{args.webport}")
    socketio.run(app, host="0.0.0.0", port=args.webport)
