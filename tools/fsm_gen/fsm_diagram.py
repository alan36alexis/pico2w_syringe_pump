#!/usr/bin/env python3
"""Genera docs/fsm_core1.html: el diagrama de la FSM para leer y compartir, en un solo archivo.

    python3 tools/fsm_gen/fsm_diagram.py            escribe la página
    python3 tools/fsm_gen/fsm_diagram.py --check    falla si no está al día

Estados, transiciones, umbrales y comandos salen de fsm.json y del código. El dibujo es el mismo
del editor (se toma de fsm_editor.html). Lo que se escribe a mano está en fsm_notes.json: qué
hacen el motor y el TMC2209 en cada estado, los cambios y los defectos conocidos.
"""
import json
import re
import sys

sys.dont_write_bytecode = True
import fsm_editor as ed  # noqa: E402

g = ed.g
HERE = g.ROOT / "tools/fsm_gen"
OUT = g.ROOT / "docs/fsm_core1.html"


def between(text, start, end):
    """Parte de fsm_editor.html entre dos marcas. Falla si el editor cambió y ya no están."""
    a = text.find(start)
    b = text.find(end, a)
    if a < 0 or b < 0:
        sys.exit(f"fsm_editor.html: no se encontró {start!r} … {end!r}")
    return text[a:b]


def commands(model):
    """[comando, estados que acepta cmd_gate, estados con transición]"""
    gate = g.gate_states(g.strip_comments(g.read(g.ROOT / "src/cmd_gate.c")))
    ids = {s["name"]: s["id"] for s in model["states"]}
    out = []
    for e in model["events"]:
        if e["name"].startswith("EV_CMD_"):
            rows = {r["from"] for r in model["transitions"] if r["event"] == e["name"]}
            out.append([e["desc"], sorted(gate.get(e["name"], ()), key=ids.get), sorted(rows, key=ids.get)])
    return out


def build():
    data = ed.Editor(g.ROOT).load()
    if data["errors"] or data["stale"]:
        sys.exit("La FSM tiene errores o el código no está al día: correr fsm_gen.py primero")
    model = data["model"]
    notes = json.loads(g.read(HERE / "fsm_notes.json"))
    names, noted = {s["name"][3:] for s in model["states"]}, set(notes["states"])
    if names != noted:
        sys.exit(f"fsm_notes.json: faltan {sorted(names - noted)}, sobran {sorted(noted - names)}")

    page = g.read(HERE / "fsm_editor.html")
    engine = "\n".join(re.search(rf"^const {n}=.*$", page, re.M)[0] for n in ("esc", "LINES", "W"))
    engine += "\n" + between(page, "let S=null", "function commit(")
    engine += between(page, "/* ---------- geometría", "/* ---------- panel")
    payload = {"model": model, "layout": data["layout"], "catalog": data["catalog"], "protected": data["protected"],
               "commands": commands(model), "notes": notes}
    parts = {"CSS": between(page, "svg text{", "dialog{"), "ENGINE": engine,
             "DATA": json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/"),
             "STATES": str(len(names)), "ROWS": str(len(model["global"]) + len(model["transitions"]))}
    return re.sub(r"@@(\w+)@@", lambda m: parts[m[1]], g.read(HERE / "fsm_diagram.html"))


def main():
    text = build()
    if "--check" in sys.argv[1:]:
        if g.read(OUT) != text:
            sys.exit("docs/fsm_core1.html no está al día: correr tools/fsm_gen/fsm_diagram.py")
        print("docs/fsm_core1.html al día")
        return
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(text, encoding="utf-8")
    print(f"Escrito {OUT.relative_to(g.ROOT)}")


if __name__ == "__main__":
    main()
