"""
main.py — Single entry point for the Robotic Arm system.

Starts:
  1. UDP discovery responder (port 37020)
  2. Flask HTTP API server (port 5000)
  3. Main-thread YOLOv8 + OpenCV + ESP32 serial vision loop (controlled via /start and /stop)

Run from the repository root:
    python main.py
"""

import signal
import threading

from werkzeug.serving import make_server

from vision.server import create_app, discovery_loop


def main() -> None:
    app, manager, cfg = create_app()

    def _handle_sigint(_signum, _frame) -> None:
        manager.shutdown()
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _handle_sigint)

    threading.Thread(
        target=discovery_loop,
        args=(cfg.server,),
        daemon=True,
    ).start()

    http_server = make_server(cfg.server.host, cfg.server.http_port, app, threaded=True)
    threading.Thread(
        target=http_server.serve_forever,
        daemon=True,
    ).start()

    print(f"[HTTP] Listening on http://{cfg.server.host}:{cfg.server.http_port}")
    print("[INFO] Ready — waiting for /start from the app (press Ctrl+C to quit)")

    try:
        manager.run_forever()
    except KeyboardInterrupt:
        print("\n[INFO] Shutting down...")
    finally:
        manager.shutdown()
        http_server.shutdown()


if __name__ == "__main__":
    main()
