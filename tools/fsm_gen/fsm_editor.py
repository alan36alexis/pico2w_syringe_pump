#!/usr/bin/env python3
"""Editor visual de la FSM de Core 1.

    python3 tools/fsm_gen/fsm_editor.py [--port 8765] [--no-browser]

Abre en el navegador un diagrama editable de fsm.json. Antes de escribir muestra el diff del código y
qué comportamientos cambian, ejecutando los tests de tools/fsm_test sobre una copia temporal.
También deja recorrer la FSM en una simulación de Core 1, con los cambios sin aplicar.
Solo atiende a esta computadora. Ver README.md en esta carpeta.
"""

import argparse
import difflib
import hashlib
import json
import math
import os
import re
import secrets
import shutil
import subprocess
import sys
import tempfile
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.dont_write_bytecode = True
import fsm_gen as g

MODEL = "tools/fsm_gen/fsm.json"
LAYOUT = "tools/fsm_gen/fsm_layout.json"
EXPECTED = "tools/fsm_test/fsm_expected.txt"
AUDIT = "tools/fsm_test/test_fsm_audit.c"
HEADERS = ["headers/fsm_states.h", "headers/fsm_rows.h", "headers/fsm_detectors.h", "headers/fsm_actions.h"]
WRITABLE = [MODEL, LAYOUT, *HEADERS, EXPECTED, AUDIT]

LINES = {"ref", "cal", "inf", "occ", "end", "flt", "man"}
MAX_BODY = 2_000_000
SIM = ["core1_main", "fsm_table", "fsm_detect", "closed_loop", "encoder_watch", "crosscore_logger"]
LIVE = ["cmd_dispatcher", "cmd_gate", "crosscore_cmd", "syringe_pump_api", *SIM[1:]]  # core1_live.c ya incluye core1_main.c
MAX_RUN_MS = 3_600_000
CFLAGS = ["-Wall", "-Wextra", "-Istubs", "-I../../headers", "-I../../lib/tmc2209"]


class Rejected(Exception):
    """El pedido no se puede cumplir; el mensaje se muestra al usuario."""


# --------------------------------------------------------------------------- posiciones

def clean_layout(layout, model):
    """Posiciones y trazos: solo claves conocidas, y nada de estados que ya no existen."""
    try:
        states = {}
        for s in model["states"]:
            p = layout["states"].get(s["name"])
            if p is None:
                continue
            x, y = float(p["x"]), float(p["y"])
            if not (math.isfinite(x) and math.isfinite(y)) or p["line"] not in LINES:
                raise ValueError
            states[s["name"]] = {"x": round(x), "y": round(y), "line": p["line"]}
            if p.get("stub") == "bottom":
                states[s["name"]]["stub"] = "bottom"
        draw = {str(k): v for k, v in layout["draw"].items() if v in ("line", "text")}
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
        raise Rejected("Las posiciones del diagrama no son válidas.")
    return {"version": 1, "states": states, "draw": draw}


def format_layout(layout):
    def block(d):
        body = ",\n".join(f"    {json.dumps(k)}: {json.dumps(v)}" for k, v in d.items())
        return "{\n" + body + "\n  }" if body else "{}"
    return f'{{\n  "version": 1,\n  "states": {block(layout["states"])},\n  "draw": {block(layout["draw"])}\n}}\n'


# --------------------------------------------------------------------------- tests sobre una copia

def compiler():
    return shutil.which("gcc") or shutil.which("clang")


def copy_tree(root, tmp, headers):
    """Copia lo necesario para compilar en la PC, con las tablas nuevas. Devuelve la carpeta de los tests."""
    for d in ("src", "headers", "lib/tmc2209", "tools/fsm_test"):
        shutil.copytree(root / d, tmp / d)
    for path, text in headers.items():
        (tmp / path).write_text(text, encoding="utf-8")
    return tmp / "tools/fsm_test"


def run(args, cwd):
    try:
        return subprocess.run(args, cwd=cwd, capture_output=True, text=True, encoding="utf-8",
                              errors="replace", timeout=60)
    except subprocess.TimeoutExpired:
        raise Rejected(f"{args[0]} tardó más de 60 s.")


def try_model(root, headers):
    """Compila y ejecuta los tests con las tablas nuevas, sin tocar el repo.

    Devuelve las referencias actualizadas de los tests, las diferencias de comportamiento y el
    resultado de la simulación de Core 1 (informativo: un cambio válido puede hacerla fallar).
    """
    cc = compiler()
    if not cc:
        return {"available": False, "errors": [], "removed": [], "added": [], "sim": [], "files": {}}

    with tempfile.TemporaryDirectory(prefix="fsm_") as tmp:
        tmp = Path(tmp)
        cwd = copy_tree(root, tmp, headers)

        def build(name, *extra):
            p = run([cc, *CFLAGS, "-o", f"./{name}.exe", f"{name}.c", *extra, "-lm"], cwd)
            if p.returncode:
                raise Rejected("El código generado no compila:\n" + p.stderr[-3000:])

        exe = lambda name: str(cwd / f"{name}.exe")
        build("test_fsm_dispatch")
        build("test_fsm_audit")
        p = run([cc, *CFLAGS, "-c", "-o", "detect.o", "../../src/fsm_detect.c"], cwd)
        if p.returncode:
            raise Rejected("El código generado no compila:\n" + p.stderr[-3000:])
        try:
            build("test_core1_sim", "-DENABLE_FSM_TABLE", *(f"../../src/{f}.c" for f in SIM))
            sim = run([exe("test_core1_sim")], cwd).stdout.splitlines()
        except Rejected:  # nombra estados del modelo: puede quedar atrás si se borra uno
            sim = ["La simulación no compila con este cambio. Actualizar tools/fsm_test/test_core1_sim.c."]

        old = (tmp / EXPECTED).read_text(encoding="utf-8").splitlines()
        run([exe("test_fsm_dispatch"), "--update"], cwd)
        expected = (tmp / EXPECTED).read_text(encoding="utf-8")
        new = expected.splitlines()

        # La cobertura de EXPECTED[] se toma de lo que informa la propia auditoría
        cells = re.findall(r"^(ST_\w+) +([GT.X?]+)(?:\s|$)", run([exe("test_fsm_audit")], cwd).stdout, re.M)
        width = max(len(s) for s, _ in cells) + 2
        body = "".join(f'    {f"[{s}]":<{width}} = "{c}",\n' for s, c in cells)
        audit, n = re.subn(r"(EXPECTED\[ST_COUNT\] = \{\n).*?(?=^\};)", lambda x: x.group(1) + body,
                           (tmp / AUDIT).read_text(encoding="utf-8"), flags=re.S | re.M)
        if n != 1:
            raise Rejected(f"No se encontró EXPECTED[] en {AUDIT}.")
        (tmp / AUDIT).write_text(audit, encoding="utf-8")
        build("test_fsm_audit")
        result = run([exe("test_fsm_audit")], cwd)
        errors = [] if result.returncode == 0 else re.findall(r"^FALLA: (.*)$", result.stdout, re.M) or ["La auditoría falla."]

    old_set, new_set = set(old), set(new)
    return {"available": True, "errors": errors,
            "removed": [x for x in old if x not in new_set], "added": [x for x in new if x not in old_set],
            "sim": sim, "files": {EXPECTED: expected, AUDIT: audit}}


# --------------------------------------------------------------------------- simulación interactiva

class Live:
    """Un core1_live en marcha. Hay uno solo: abrir otro cierra el anterior."""

    def __init__(self):
        self.lock = threading.Lock()
        self.dir = self.proc = self.id = None

    def start(self, root, headers):
        cc = compiler()
        if not cc:
            raise Rejected("Para simular hace falta gcc.")
        with self.lock:
            self._close()
            self.dir = tempfile.TemporaryDirectory(prefix="fsm_sim_")
            cwd = copy_tree(root, Path(self.dir.name), headers)
            p = run([cc, *CFLAGS, "-O1", "-DENABLE_FSM_TABLE", "-o", "./core1_live.exe", "core1_live.c",
                     *(f"../../src/{f}.c" for f in LIVE), "-lm"], cwd)
            if p.returncode:
                self._close()
                raise Rejected("El código generado no compila:\n" + p.stderr[-3000:])
            self.exe = str(cwd / "core1_live.exe")
            return self._launch()

    def restart(self, sim_id):
        with self.lock:
            self._mine(sim_id)
            self._stop()
            return self._launch()

    def step(self, sim_id, orders, ms, until_change):
        with self.lock:
            self._mine(sim_id)
            return self._run(orders, ms, until_change)

    def close(self, sim_id=None):
        with self.lock:
            if sim_id is None or sim_id == self.id:
                self._close()

    def _mine(self, sim_id):
        if not self.proc or sim_id != self.id:
            raise Rejected("Esta simulación se cerró porque se abrió otra.")

    def _launch(self):
        self.proc = subprocess.Popen([self.exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                     text=True, encoding="utf-8", errors="replace", bufsize=1)
        self.id = secrets.token_hex(8)
        return {"id": self.id, **self._run([], 0, False)}

    def _run(self, orders, ms, until_change):
        guard = threading.Timer(20, self.proc.kill)
        guard.start()
        try:
            self.proc.stdin.write("".join(o + "\n" for o in orders) + f"run {ms} {int(until_change)}\n")
            self.proc.stdin.flush()
            line = self.proc.stdout.readline()
        except OSError:
            line = ""
        finally:
            guard.cancel()
        if not line:
            self._stop()
            raise Rejected("La simulación terminó de golpe: el programa falló o tardó demasiado. Volvé a iniciarla.")
        return json.loads(line)

    def _stop(self):
        if self.proc:
            self.proc.kill()
            self.proc.communicate()
        self.proc = self.id = None

    def _close(self):
        self._stop()
        if self.dir:
            self.dir.cleanup()
        self.dir = None


def sim_orders(items):
    """Pasa los pedidos de la página al formato de core1_live, sin dejar colar otras líneas."""
    out = []
    for kind, *args in items:
        if kind == "cmd":
            text = str(args[0]).strip()
            if not text or len(text.encode()) > 200 or not text.isprintable():
                raise Rejected("Ese comando no es válido.")
            out.append("cmd " + text)
        elif kind == "set" and re.fullmatch(r"[a-z_]{1,31}", str(args[0])) and math.isfinite(float(args[1])):
            out.append(f"set {args[0]} {float(args[1])}")
        else:
            raise ValueError("orden desconocida")
    return out


# --------------------------------------------------------------------------- operaciones

class Editor:
    def __init__(self, root):
        self.root = Path(root)
        self.live = Live()

    def read(self, path):
        return g.read(self.root / path)

    def revision(self):
        """Cambia si alguien modifica en disco algún archivo que el editor escribe."""
        h = hashlib.sha256()
        for path in [*WRITABLE, "src/fsm_table.c", "src/core1_main.c"]:
            h.update((path + "\0" + (self.read(path) or "") + "\0").encode())
        return h.hexdigest()

    def load(self):
        model = json.loads(self.read(MODEL))
        layout = json.loads(self.read(LAYOUT) or '{"states": {}, "draw": {}}')
        err, warn = g.validate(model, g.load_context(self.root))
        stale = not err and any(self.read(p) != text for p, text in g.generate(model).items())
        return {"model": model, "layout": clean_layout(layout, model), "errors": err, "warnings": warn,
                "stale": stale, "revision": self.revision(),
                "catalog": self.catalog(),
                "protected": sorted([e, t, a, gd or ""] for e, t, a, gd in g.PROTECTED_GLOBAL)}

    def catalog(self):
        """Sensores, umbrales y bloques que ofrece la página. Los valores de fábrica salen de system_config.h."""
        config = self.read("headers/system_config.h") or ""
        thresholds = {}
        for key, t in g.THRESHOLDS.items():
            default = re.search(rf"#define {t['macro']}\b[\s\\]*([\d.]+)f", config)
            thresholds[key] = {"name": t["name"], "sensor": t["sensor"], "default": float(default[1]) if default else None}
        core1 = g.strip_comments(self.read("src/core1_main.c") or "")
        return {"handEmitted": sorted(set(re.findall(r"\bactive_event = (i?EV_\w+)", core1)) - {"EV_NONE"} | {"iEV_ENCODER_FAULT"}),
                "sensors": g.SENSORS, "thresholds": thresholds, "alarms": g.ALARMS, "maxSamples": g.MAX_SAMPLES,
                "blocks": {k: {"name": b["name"], "motor": b.get("motor", False), "moves": b.get("moves"),
                               "args": b.get("args", {})} for k, b in g.BLOCKS.items()}}

    def check(self, body):
        err, warn = g.validate(body["model"], g.load_context(self.root))
        return {"errors": err, "warnings": warn}

    def sim(self, body):
        """Simulación paso a paso del modelo que está en la página, aplicado o no."""
        op = body["op"]
        if op == "start":
            err, _ = g.validate(body["model"], g.load_context(self.root))
            return {"errors": err} if err else self.live.start(self.root, g.generate(body["model"]))
        if op == "restart":
            return self.live.restart(body["id"])
        if op == "step":
            ms = int(body["ms"])
            if not 0 <= ms <= MAX_RUN_MS:
                raise ValueError("tiempo fuera de rango")
            return self.live.step(body["id"], sim_orders(body["orders"]), ms, bool(body.get("until_change")))
        if op == "stop":
            self.live.close(body["id"])
            return {}
        raise ValueError("operación desconocida")

    def review(self, body):
        """Todo lo que cambiaría en disco. No escribe nada."""
        if body.get("revision") != self.revision():
            raise Rejected("Los archivos de la FSM cambiaron en disco desde que se abrió el editor. "
                           "Recargá la página: los cambios sin aplicar se pierden.")
        model = body["model"]
        err, warn = g.validate(model, g.load_context(self.root))
        if err:
            return {"errors": err, "warnings": warn}
        headers = g.generate(model)
        tests = try_model(self.root, headers)
        files = {MODEL: g.format_model(model), LAYOUT: format_layout(clean_layout(body["layout"], model)),
                 **headers, **tests.pop("files")}
        changed = {p: t for p, t in files.items() if t != self.read(p)}
        diffs = [{"path": p, "diff": "".join(difflib.unified_diff(
            (self.read(p) or "").splitlines(True), t.splitlines(True), "antes", "después"))} for p, t in changed.items()]
        ticket = hashlib.sha256(json.dumps([body["revision"], changed], sort_keys=True).encode()).hexdigest()
        return {"errors": tests["errors"], "warnings": warn, "tests": tests, "diffs": diffs, "ticket": ticket,
                "files": changed}

    def apply(self, body):
        """Escribe exactamente lo que se mostró en la última revisión."""
        r = self.review(body)
        if r["errors"]:
            raise Rejected("Hay errores sin resolver.")
        if body.get("ticket") != r["ticket"]:
            raise Rejected("El cambio no coincide con el que se revisó. Volvé a revisarlo.")
        temps = []
        try:
            for path, text in r["files"].items():
                tmp = self.root / (path + ".tmp")
                temps.append(tmp)
                tmp.write_text(text, encoding="utf-8", newline="\n")
            for path in r["files"]:
                os.replace(self.root / (path + ".tmp"), self.root / path)
        finally:
            for tmp in temps:
                tmp.unlink(missing_ok=True)
        return {"written": sorted(r["files"]), **self.load()}


# --------------------------------------------------------------------------- HTTP

def make_handler(editor, token, port):
    hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class Handler(BaseHTTPRequestHandler):
        def reply(self, status, data, ctype="application/json"):
            raw = data if isinstance(data, bytes) else json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", f"{ctype}; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Security-Policy",
                             "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'")
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.headers.get("Host") not in hosts:
                return self.reply(403, {"error": "Host no permitido"})
            if self.path != "/":
                return self.reply(404, {"error": "No existe"})
            html = (g.HERE / "fsm_editor.html").read_text(encoding="utf-8").replace("@@TOKEN@@", token)
            self.reply(200, html.encode(), "text/html")

        def do_POST(self):
            # El token está solo en la página: otro sitio abierto en el navegador no puede escribir
            if self.headers.get("Host") not in hosts or not secrets.compare_digest(self.headers.get("X-Token", ""), token):
                return self.reply(403, {"error": "El editor se reinició. Recargá la página."})
            handlers = {"/api/load": lambda b: editor.load(), "/api/check": editor.check,
                        "/api/review": editor.review, "/api/apply": editor.apply, "/api/sim": editor.sim}
            if self.path not in handlers:
                return self.reply(404, {"error": "No existe"})
            try:
                size = int(self.headers.get("Content-Length", 0))
                if not 0 <= size <= MAX_BODY:
                    raise Rejected("Pedido demasiado grande.")
                body = json.loads(self.rfile.read(size) or "{}")
                if not isinstance(body, dict):
                    raise ValueError("se esperaba un objeto")
                result = handlers[self.path](body)
                result.pop("files", None)
                self.reply(200, result)
            except Rejected as e:
                self.reply(409, {"error": str(e)})
            except (ValueError, KeyError, TypeError) as e:
                self.reply(400, {"error": f"Datos inválidos: {e}"})
            except OSError as e:
                self.reply(500, {"error": f"No se pudo leer o escribir: {e}"})

        def log_message(self, fmt, *args):
            pass

    return Handler


def serve(editor, port, token=None):
    server = ThreadingHTTPServer(("127.0.0.1", port), None)
    server.RequestHandlerClass = make_handler(editor, token or secrets.token_urlsafe(24), server.server_port)
    return server


def main():
    ap = argparse.ArgumentParser(description="Editor visual de la FSM de Core 1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true", help="no abrir el navegador")
    args = ap.parse_args()
    try:
        editor = Editor(g.ROOT)
        server = serve(editor, args.port)
    except OSError as e:
        print(f"ERROR: no se pudo usar el puerto {args.port}: {e.strerror}. Probar con --port.")
        return 1
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"Editor de la FSM en {url}\nCtrl+C para cerrar.")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
    finally:
        editor.live.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
