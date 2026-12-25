#!/usr/bin/env python3
"""Comprueba que fsm_gen.py acepte el modelo actual y rechace cambios inválidos.

    python3 tools/fsm_gen/test_fsm_gen.py
"""

import copy
import json
import sys

sys.dont_write_bytecode = True
import fsm_gen as g

MODEL = json.loads(g.read(g.MODEL))
CTX = {**g.load_context(), "header": g.gen_states_h(MODEL)}
NO_C = {**CTX, "sources": {"src/fsm_table.c": CTX["sources"]["src/fsm_table.c"]}}


def row(m, state, event):
    return next(r for r in m["transitions"] if r["from"] == state and r["event"] == event)


def add(m, state, event, to, action):
    m["transitions"].append({"from": state, "event": event, "to": to, "action": action})


def block(m, *steps, to="ST_FAULT"):
    """Action por bloques en una transición nueva desde ST_DISPENSING, con el motor en marcha."""
    m["actions"].append({"name": "act_nueva", "desc": "x", "steps": list(steps)})
    add(m, "ST_DISPENSING", "EV_CMD_RESET", to, "act_nueva")


def det(m, **changes):
    m["detectors"][1].update(changes)


MOVE = {"do": "move", "mm": -2, "um_s": 200}

# (qué se cambia, cómo, texto que debe aparecer en el error)
REJECTED = [
    ("quitar una protección", lambda m: m["global"].pop(0), "protección ausente"),
    ("quitar el guard de una protección", lambda m: m["global"][0].pop("guard"), "protección ausente"),
    ("anteponer una regla a una protección", lambda m: m["global"].insert(
        0, {"event": "iEV_TIMEOUT", "to": "ST_UNHOMED", "action": "act_stub"}), "interfiere"),
    ("salir de ST_FAULT con otro comando", lambda m: add(
        m, "ST_FAULT", "EV_CMD_HOME", "ST_HOMING", "act_home_start"), "solo puede salir"),
    ("dejar ST_FAULT sin salida", lambda m: m["transitions"].remove(
        row(m, "ST_FAULT", "EV_CMD_RESET")), "solo puede salir"),
    ("renumerar un estado", lambda m: m["states"][5].update(id=30), "cambió de id"),
    ("borrar un estado sin retirar su id", lambda m: m["states"].pop(8), "retired_state_ids"),
    ("usar un id retirado", lambda m: m["retired_state_ids"].append(3), "está retirado"),
    ("repetir un id", lambda m: m["states"][5].update(id=4), "id 4 repetido"),
    ("repetir una fila", lambda m: add(
        m, "ST_UNHOMED", "EV_CMD_HOME", "ST_HOMING", "act_home_start"), "otra fila anterior"),
    ("fila tapada por una global", lambda m: add(
        m, "ST_DISPENSING", "iEV_LSW_END_HIT", "ST_FAULT", "act_fault_stop"), "regla global"),
    ("action sin función en C", lambda m: m["actions"].append(
        {"name": "act_nueva", "desc": "x"}), "no está definida"),
    ("destino inexistente", lambda m: row(
        m, "ST_UNHOMED", "EV_CMD_HOME").update(to="ST_X"), "no existe"),
    ("movimiento sin respuesta a su final", lambda m: m["transitions"].remove(
        row(m, "ST_HOMING", "iEV_TARGET_REACHED")), "no atiende"),
    ("estado sin salida", lambda m: m["states"].append(
        {"id": 99, "name": "ST_NUEVO", "desc": "x"}), "sin salida"),
    ("código dentro de un texto", lambda m: m["states"][0].update(desc="*/ int x;"), "marcas de comentario"),
    ("id que no es número", lambda m: m["states"][0].update(id="0"), "valor inválido"),
    ("borrar un estado que usa el C", lambda m: retire(m), "todavía se usa en src/cmd_gate.c"),
    ("sentido de movimiento inválido", lambda m: m["actions"][2].update(moves=True), "valor inválido"),
    ("quitar la detección de oclusión", lambda m: m["detectors"].pop(1), "protección ausente"),
    ("invertir la detección de oclusión", lambda m: det(m, op="<"), "protección ausente"),
    ("quitar la transición de oclusión", lambda m: m["transitions"].remove(
        row(m, "ST_DISPENSING", "iEV_OCCLUSION_DETECTED")), "ST_DISPENSING infunde y no atiende"),
    ("KVO sin atender la oclusión", lambda m: m["transitions"].remove(
        row(m, "ST_KVO", "iEV_OCCLUSION_DETECTED")), "ST_KVO infunde y no atiende"),
    ("detector sobre una protección", lambda m: m["detectors"].append(
        {**m["detectors"][0], "event": "iEV_TIMEOUT"}), "no se puede reemplazar"),
    ("detector de un evento que emite el C", lambda m: m["detectors"].append(
        {**m["detectors"][0], "event": "iEV_LSW_START_RELEASED"}), "ya lo emite"),
    ("detector de un evento inexistente", lambda m: det(m, event="iEV_X"), "no existe"),
    ("sensor inexistente", lambda m: det(m, sensor="ph"), "no existe"),
    ("umbral de otro sensor", lambda m: det(m, sensor="bubble"), "no existe para burbuja"),
    ("umbral que nunca se alcanza", lambda m: det(m, threshold=3.3), "tiene que estar entre"),
    ("umbral que no es un número", lambda m: det(m, threshold=float("nan")), "valor inválido"),
    ("cero lecturas", lambda m: det(m, samples=0), "valor inválido"),
    ("tiempo menor que", lambda m: m["detectors"].append(
        {**m["detectors"][0], "event": "iEV_LSW_END_CONTINUE", "sensor": "time", "op": "<", "threshold": 5}), "solo se compara"),
    ("sensor que vuelve al mismo estado", lambda m: row(
        m, "ST_DISPENSING", "iEV_OCCLUSION_DETECTED").update(to="ST_DISPENSING"), "se repetiría"),
    ("sensor en una regla global", lambda m: m["global"].append(
        {"event": "iEV_CONTACT_DETECTED", "to": "ST_OCCLUSION_PAUSED", "action": "act_stop_occ_paused"}), "se repetiría"),
    ("bloque desconocido", lambda m: block(m, {"do": "buzzer"}), "desconocido"),
    ("bloque sin sus datos", lambda m: block(m, {"do": "move", "mm": 2}), "lleva"),
    ("movimiento fuera del recorrido", lambda m: block(m, {**MOVE, "mm": 200}), "fuera de rango"),
    ("movimiento nulo", lambda m: block(m, {**MOVE, "mm": 0}), "movimiento mínimo"),
    ("código dentro de un bloque", lambda m: block(m, {**MOVE, "um_s": "1); x("}), "fuera de rango"),
    ("dos órdenes al motor", lambda m: block(m, {"do": "stop"}, MOVE), "solo puede dar una orden"),
    ("action sin bloques", lambda m: block(m), "ningún bloque"),
    ("bloques y función a mano", lambda m: m["actions"][0].update(steps=[{"do": "stop"}]), "también está escrita"),
    ("mover hacia un estado que no espera el final", lambda m: block(m, MOVE, to="ST_READY_AT_HOME"), "lanza un movimiento"),
    ("frenar hacia un estado que no espera el final", lambda m: block(
        m, {"do": "brake"}, to="ST_READY_AT_HOME"), "lanza un movimiento"),
    ("dejar el motor en marcha sin control", lambda m: block(
        m, {"do": "alarm", "alarm": "eot", "severity": 2}, to="ST_READY_AT_HOME"), "sigue en marcha"),
    ("seguir la dosis sin saber si queda", lambda m: row(
        m, "ST_OCCLUSION_PAUSED", "EV_CMD_RESUME_DISPENSE").pop("guard"), "necesita la condición"),
    *((f"{name} sin su condición", lambda m, name=name: next(
        r for r in m["transitions"] if r["action"] == name).pop("guard"), "necesita la condición")
      for name in ("act_next_segment", "act_dose_to_kvo", "act_resume_kvo")),
    ("lista mal formada", lambda m: m.update(states=[1]), "se esperaba una lista"),
]


def rename(m):
    text = json.dumps(m).replace("ST_SYRINGE_ENGAGED", "ST_ENGAGED")
    m.clear()
    m.update(json.loads(text))


def retire(m):
    m["states"].pop(8)
    m["transitions"] = [r for r in m["transitions"] if "ST_SET_NEW_DISPENSE" not in (r["from"], r["to"])]
    m["retired_state_ids"].append(8)


ACCEPTED = [("modelo actual", lambda m: None), ("cambiar un nombre", rename), ("retirar un estado", retire),
            ("detener y avisar con bloques", lambda m: block(
                m, {"do": "stop"}, {"do": "alarm", "alarm": "eot", "severity": 2}, to="ST_READY_AT_HOME")),
            ("retroceder con bloques", lambda m: block(m, MOVE, to="ST_OCCLUSION_RELEASE")),
            ("umbral fijo", lambda m: m["detectors"][0].update(threshold=0.25, samples=5))]

# Avisos que deben aparecer al cruzar el modelo con el firmware
WARNED = [
    ("evento que no se emite en ese estado", lambda m: add(
        m, "ST_READY_AT_HOME", "iEV_LSW_END_RELEASED", "ST_END_OF_TRAVEL", "act_stop_at_eot"), "solo emite"),
    ("evento que nadie emite", lambda m: m["detectors"].pop(0), "nada lo emite"),
    ("oclusión con umbral fijo", lambda m: det(m, threshold=0.7), "no usa el umbral"),
    ("comando que cmd_gate rechaza", lambda m: add(
        m, "ST_SYRINGE_ENGAGED", "EV_CMD_HOME", "ST_HOMING", "act_home_start"), "cmd_gate.c rechaza"),
    ("comando sin transición", lambda m: m["transitions"].remove(
        row(m, "ST_READY_AT_HOME", "EV_CMD_SEARCH_SYRINGE")), "no hay transición"),
]


def main():
    fail = 0
    base_warn = set(g.validate(MODEL, CTX)[1])
    cases = ([(n, c, w, "err") for n, c, w in REJECTED] + [(n, c, None, "ok") for n, c in ACCEPTED]
             + [(n, c, w, "warn") for n, c, w in WARNED])
    for name, change, want, kind in cases:
        m = copy.deepcopy(MODEL)
        change(m)
        # Los cambios aceptados se prueban sin los usos en C, que hay que quitar antes
        err, warn = g.validate(m, NO_C if kind == "ok" else CTX)
        found = err if kind == "err" else [w for w in warn if w not in base_warn]
        ok = not err if kind == "ok" else any(want in e for e in found)
        if not ok:
            fail += 1
            print(f"FALLA: {name}: {found if kind != 'ok' else err}")

    # Todo bloque tiene su función en C, y los datos llegan con sus unidades (mm -> µm)
    fsm_c = CTX["sources"]["src/fsm_table.c"]
    m = copy.deepcopy(MODEL)
    block(m, MOVE)
    texts = {"los bloques existen en C": all(f"static inline void do_{b}(" in fsm_c for b in g.BLOCKS),
             "el movimiento se genera en µm": "do_move(ctx, -2000.0f, 200.0f);" in g.gen_actions_h(m),
             "el umbral configurable no lleva valor": "DET_THR_OCCLUSION, 0.0f, 3 }" in g.gen_detectors_h(m)}
    for name in (n for n, ok in texts.items() if not ok):
        fail += 1
        print(f"FALLA: {name}")
    print(f"RESULTADO: {'FALLA' if fail else 'OK'}: {len(cases) + len(texts)} casos")
    return 1 if fail else 0


if __name__ == "__main__":
    sys.exit(main())
