"""Command line: wires config, service and HTTP server together and runs them."""

import argparse
import signal
import subprocess
import threading
from pathlib import Path

from .config import CONFIG_FILE, DEFAULT_PORT, RECORDINGS_DIR, Config
from .http import Server
from .service import CamService


def local_addresses():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout
    except OSError:
        return []
    return [a for a in out.split() if ":" not in a and not a.startswith("172.17.")]


def main(argv=None):
    ap = argparse.ArgumentParser(prog="camstream",
                                 description="Pick a camera in the browser, watch and record it.")
    ap.add_argument("--host", default="0.0.0.0", help="address to listen on (default all)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--config", type=Path, default=CONFIG_FILE)
    ap.add_argument("--recordings", type=Path, default=RECORDINGS_DIR,
                    help=f"where recordings go (default {RECORDINGS_DIR})")
    ap.add_argument("--no-auth", action="store_true", help="skip the access token")
    ap.add_argument("--verbose", action="store_true", help="log every request")
    ap.add_argument("--print-url", action="store_true", help="print the access links and exit")
    args = ap.parse_args(argv)

    config = Config(args.config)
    suffix = "" if args.no_auth else f"/?token={config.token}"
    links = [f"http://{a}:{args.port}{suffix}" for a in local_addresses() or ["localhost"]]
    if args.print_url:
        print("\n".join(links))
        return

    service = CamService(config, args.recordings)
    service.sources.rescan()
    server = Server((args.host, args.port), service,
                    token=None if args.no_auth else config.token, verbose=args.verbose)

    def shutdown(*_):
        server.stopping = True
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    names = ", ".join(f"{s.name} ({s.public()['device']})" for s in service.sources.all())
    print(f"camstream on port {args.port}. Sources: {names or 'none'}", flush=True)
    print("Open:\n  " + "\n  ".join(links), flush=True)
    try:
        server.serve_forever()
    finally:
        service.shutdown()
        server.server_close()
