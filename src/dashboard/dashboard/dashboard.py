import logging
import threading
import time

from flask import Flask, jsonify, render_template


class Dashboard:

    def __init__(self, deliver=None):
        # deliver is called with no arguments and returns (success, message)
        self.deliver = deliver
        self.lock = threading.Lock()
        self.state = None
        self.modules = []
        self.received = None

    def update_status(self, state, modules):
        # state is a name like 'GOOD'; modules is a list of dicts with
        # 'name', 'state', 'detail', and 'stamp' keys
        with self.lock:
            self.state = state
            self.modules = modules
            self.received = time.monotonic()

    def get_status(self):
        with self.lock:
            if self.received is None:
                return {"age": None, "state": "INIT", "modules": []}
            return {
                "age": time.monotonic() - self.received,
                "state": self.state,
                "modules": self.modules,
            }

    def create_app(self):
        app = Flask(__name__)
        logging.getLogger("werkzeug").setLevel(
            logging.ERROR
        )  # silence per-request logs from polling

        @app.route("/")
        def index():
            return render_template("index.html")

        @app.route("/status")
        def status():
            return jsonify(self.get_status())

        @app.route("/deliver", methods=["POST"])
        def deliver():
            if self.deliver is None:
                return jsonify({"success": False, "message": "deliver not available"})
            success, message = self.deliver()
            return jsonify({"success": success, "message": message})

        return app
