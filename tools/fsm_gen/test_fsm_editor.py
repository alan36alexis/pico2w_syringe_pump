#!/usr/bin/env python3
"""Prueba el servidor del editor sobre una copia temporal del repo. No abre el navegador.

    python3 tools/fsm_gen/test_fsm_editor.py
"""

import copy
import json
import shutil
import sys
import tempfile
import threading
import urllib.error
import urllib.request
from pathlib import Path

sys.dont_write_bytecode = True
import fsm_editor as ed

fails = 0


def check(name, ok, detail=""):
    global fails
    if not ok:
        fails += 1
        print(f"FALLA: {name} {detail}")


def rejected(name, fn, text):
    try:
        fn()
        check(name, False, "fue aceptado")
    except ed.Rejected as e:
        check(name, text in str(e), str(e))


def snapshot(root):
    return {p: ed.g.read(root / p) for p in ed.WRITABLE}


def post(url, path, body, **headers):
    req = urllib.request.Request(url + path, json.dumps(body).encode(), headers)
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            return r.status, json.load(r)
    except urllib.error.HTTPError as e:
        return e.code, json.load(e)


def add_state(body):
    m = body["model"]
    m["states"].append({"id": 22, "name": "ST_PAUSED", "desc": "Infusión en pausa"})
    m["events"].append({"id": 23, "name": "iEV_BUBBLE_DETECTED", "desc": "Aire en la línea"})
    m["detectors"].append({"event": "iEV_BUBBLE_DETECTED", "sensor": "bubble", "op": "<", "threshold": 1.5, "samples": 3})
    m["actions"].append({"name": "act_stop_on_air", "desc": "Detiene por aire en la línea", "steps": [{"do": "stop"}]})
    m["transitions"].append({"from": "ST_DISPENSING", "event": "iEV_BUBBLE_DETECTED", "to": "ST_PAUSED", "action": "act_stop_on_air"})
    m["transitions"].append({"from": "ST_PAUSED", "event": "EV_CMD_RESET", "to": "ST_UNHOMED", "action": "act_reset_to_unhomed"})
    body["layout"]["states"]["ST_PAUSED"] = {"x": 60, "y": 1200, "line": "inf"}


def simulate(editor, body):
    sim = lambda op, **k: editor.sim({"op": op, **k})
    s = sim("start", model=body["model"])
    step = lambda *orders, ms=20, until=False: sim("step", id=s["id"], orders=list(orders), ms=ms, until_change=until)
    cmd = lambda text, **k: step(["cmd", text], **k)
    reason = lambda x: next(i["reason"] for i in x["items"] if i["k"] == "cmd")

    check("simulación: arranca sin referencia", s["state"] == "ST_UNHOMED", s["state"])
    check("simulación: cmd_gate valida", reason(cmd("fsm_dispense,1000,100")) == "invalid_state")
    x = cmd("fsm_home,1500", until=True, ms=1000)
    check("simulación: para en el cambio de estado", x["state"] == "ST_HOMING" and x["t"] < 1000, x["state"])
    check("simulación: homing", step(ms=20000)["state"] == "ST_READY_AT_HOME")
    check("simulación: contacto", cmd("fsm_search,1200", ms=20000)["state"] == "ST_SYRINGE_ENGAGED")
    x = cmd("fsm_dispense,1000,200", ms=10000)
    check("simulación: dosis", x["state"] == "ST_DISPENSE_COMPLETED" and abs(x["dose"] - 1000) < 12, x)
    check("simulación: informa el evento", any(i.get("ev") == "iEV_TARGET_REACHED" for i in x["items"]))
    cmd("fsm_cont")
    check("simulación: dosis que no entra", reason(cmd("fsm_dispense,90000,100")) == "exceeds_travel")
    cmd("config_kvo,1,5")
    x = cmd("fsm_dispense,300,200,400,100", ms=3000)
    check("simulación: segundo tramo", x["state"] == "ST_DISPENSING" and x["target"] == 700 and 290 < x["dose"] < 700, x)
    x = step(ms=20000)
    check("simulación: sigue en KVO", x["state"] == "ST_KVO" and x["moving"] and 0 < x["v"] < 20, x)
    x = cmd("stop", ms=60)
    check("simulación: STOP corta el KVO", x["state"] == "ST_UNHOMED" and not x["moving"], x["state"])
    x = cmd("nsteps,100000,2000", ms=500)
    check("simulación: comando de banco", x["state"] == "ST_MANUAL_OVERRIDE" and x["moving"])
    x = step(["set", "encoder", 0], ["cmd", "stop"], ms=60)
    check("simulación: STOP detiene", x["state"] == "ST_UNHOMED" and not x["moving"], x["state"])
    for name, orders, ms in (("otra línea", [["cmd", "stop\nrun 1 0"]], 0), ("clave rara", [["set", "a b", 1]], 0),
                             ("orden desconocida", [["run", "1"]], 0), ("tiempo negativo", [], -1)):
        try:
            step(*orders, ms=ms)
            check("simulación: rechaza " + name, False)
        except (ed.Rejected, ValueError):
            pass
    again = sim("restart", id=s["id"])
    check("simulación: reinicia", again["state"] == "ST_UNHOMED" and again["t"] < 1000 and again["id"] != s["id"])
    rejected("simulación: página vieja", lambda: step(), "se cerró")
    bad = copy.deepcopy(body["model"])
    bad["global"].pop(0)
    check("simulación: no arranca con errores", bool(sim("start", model=bad)["errors"]))
    where = Path(editor.live.dir.name)
    editor.live.close()
    check("simulación: borra la copia temporal", not where.exists())


def main():
    with tempfile.TemporaryDirectory(prefix="fsm_ed_") as tmp:
        root = Path(tmp)
        for d in ("src", "headers", "lib/tmc2209", "tools/fsm_test", "tools/fsm_gen", "nodered", "ai_comm"):
            shutil.copytree(ed.g.ROOT / d, root / d)
        editor = ed.Editor(root)
        before = snapshot(root)
        loaded = editor.load()
        fresh = lambda: copy.deepcopy({k: editor.load()[k] for k in ("model", "layout", "revision")})

        check("el código está al día", not loaded["stale"] and not loaded["errors"], loaded["errors"])
        check("sin cambios no hay nada que escribir", editor.review(fresh())["diffs"] == [])

        body = fresh()
        add_state(body)
        r = editor.review(body)
        check("revisar no escribe", snapshot(root) == before)
        check("estado nuevo sin errores", r["errors"] == [], r["errors"])
        rejected("aplicar sin revisar", lambda: editor.apply(body), "Volvé a revisarlo")
        other = copy.deepcopy(body)
        other["model"]["states"][0]["desc"] = "otra"
        rejected("aplicar algo distinto a lo revisado", lambda: editor.apply({**other, "ticket": r["ticket"]}), "Volvé a revisarlo")
        rejected("posición inválida", lambda: editor.review(
            {**body, "layout": {"states": {"ST_FAULT": {"x": "nan", "y": 0, "line": "flt"}}, "draw": {}}}), "posiciones")

        if r["tests"]["available"]:
            check("simula Core 1 sin fallas", r["tests"]["sim"][-1].startswith("OK"), r["tests"]["sim"])
            check("informa el comportamiento nuevo", any("ST_PAUSED" in x for x in r["tests"]["added"]))
            w = editor.apply({**body, "ticket": r["ticket"]})
            check("escribe todos los archivos", len(w["written"]) == len(ed.WRITABLE), w["written"])
            again = editor.review(fresh())
            check("después de aplicar queda al día", again["diffs"] == [] and again["errors"] == [])
            check("sin temporales", not list(root.rglob("*.tmp")))
            rejected("archivos cambiados en disco", lambda: editor.review(body), "cambiaron en disco")
            # Un cambio que rompe un escenario se informa, pero no impide aplicar
            body = fresh()
            next(r for r in body["model"]["transitions"] if r["from"] == "ST_SEARCHING_SYRINGE")["to"] = "ST_READY_AT_HOME"
            r = editor.review(body)
            check("la simulación informa un flujo roto", r["tests"]["sim"][-1].startswith("FALLA") and "ticket" in r, r["errors"])
        else:
            print("aviso: no hay gcc, no se prueba la aplicación completa")

        if r["tests"]["available"]:
            simulate(editor, fresh())

        broken = fresh()
        broken["model"]["global"].pop(0)
        check("no aplica sin una protección", "ticket" not in editor.review(broken))

        server = ed.serve(editor, 0, "secreto")
        threading.Thread(target=server.serve_forever, daemon=True).start()
        url = f"http://127.0.0.1:{server.server_port}"
        try:
            check("solo escucha en esta computadora", server.server_address[0] == "127.0.0.1")
            check("sin token no responde", post(url, "/api/load", {})[0] == 403)
            check("otro Host no responde", post(url, "/api/load", {}, Host="otro.com", **{"X-Token": "secreto"})[0] == 403)
            check("con token responde", post(url, "/api/load", {}, **{"X-Token": "secreto"})[0] == 200)
            check("datos inválidos", post(url, "/api/check", {}, **{"X-Token": "secreto"})[0] == 400)
        finally:
            server.shutdown()
            server.server_close()

    print(f"RESULTADO: {'FALLA' if fails else 'OK'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
