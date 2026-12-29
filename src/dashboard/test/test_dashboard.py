import sys
import types
import unittest

# dashboard.py imports flask at module level, but update_status/get_status
# don't use it; stub the module so the tests run without flask installed.
_flask = types.ModuleType("flask")


class _Flask:
    def __init__(self, *args, **kwargs):
        pass

    def route(self, *args, **kwargs):
        def decorator(func):
            return func

        return decorator


_flask.Flask = _Flask
_flask.jsonify = lambda *args, **kwargs: None
_flask.render_template = lambda *args, **kwargs: ""
sys.modules.setdefault("flask", _flask)

from dashboard.dashboard import Dashboard  # noqa: E402


class TestDashboard(unittest.TestCase):
    def test_initial_status(self):
        status = Dashboard().get_status()
        self.assertEqual(status, {"age": None, "state": "INIT", "modules": []})

    def test_update_status(self):
        dashboard = Dashboard()
        modules = [{"name": "control", "state": "GOOD", "detail": "", "stamp": 0.0}]
        dashboard.update_status("GOOD", modules)
        status = dashboard.get_status()
        self.assertEqual(status["state"], "GOOD")
        self.assertEqual(status["modules"], modules)
        self.assertIsNotNone(status["age"])


if __name__ == "__main__":
    unittest.main()
