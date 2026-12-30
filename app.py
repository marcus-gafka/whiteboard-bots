"""Starts Whiteboard Bots and opens it in the browser."""

import threading
import webbrowser

import uvicorn

from webapp.server import app

HOST, PORT = "127.0.0.1", 8000

if __name__ == "__main__":
    threading.Timer(1.0, webbrowser.open, [f"http://{HOST}:{PORT}"]).start()
    uvicorn.run(app, host=HOST, port=PORT)
