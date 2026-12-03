import json
import os
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.abspath("."))
from robot.scout_robot import execute_command
from web.caimex_client import analyze_telemetry

STATIC_DIR = os.path.join(os.path.abspath("."), "web", "static")

class AerionixHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=STATIC_DIR, **kwargs)

    def do_POST(self):
        if self.path == "/api/scout":
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
                mode = body.get("mode", "replay")
                rows = body.get("rows", [1, 2, 3, 4])
                question = body.get("question", "")
                command = {"action": "scout", "rows": rows, "mode": mode}
                telemetry = execute_command(command)
                ai_result = analyze_telemetry(telemetry, farmer_question=question)
                response = {"command": command, "telemetry": telemetry, "ai": ai_result}
                data = json.dumps(response, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except Exception as exc:
                err = json.dumps({"error": str(exc)}).encode("utf-8")
                self.send_response(500)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(err)))
                self.end_headers()
                self.wfile.write(err)
        else:
            self.send_error(404, "Not Found")

if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8000))
    server = ThreadingHTTPServer(("0.0.0.0", port), AerionixHandler)
    print(f"Aerionix Agro-Bot server running at http://localhost:{port}")
    server.serve_forever()
