# Editor y generador de la FSM de Core 1

`fsm.json` es la única fuente de estados, eventos, transiciones y detectores de sensores. `fsm_gen.py` lo valida y genera:

| Archivo | Contenido |
|---|---|
| `headers/fsm_states.h` | `Core1State_t`, `Core1Event_t` y sus nombres |
| `headers/fsm_rows.h` | Tablas `GLOBAL[]` y `TRANSITIONS[]` |
| `headers/fsm_detectors.h` | Tabla `DETECTORS[]`: qué lectura de sensor produce cada evento |
| `headers/fsm_actions.h` | Actions armadas con bloques |

No editar los generados a mano. Los guards, `fsm_dispatch()` y las actions sin bloques se escriben en
`src/fsm_table.c`; el JSON solo los nombra. Solo hace falta Python 3 y no forma parte del build de CMake:
los headers generados se versionan.

## Editor visual

```bash
python3 tools/fsm_gen/fsm_editor.py
```

Abre el diagrama en el navegador (`http://127.0.0.1:8765`, solo accesible desde esta computadora). Permite
agregar, cambiar y borrar:

- **Estados y transiciones**, sobre el diagrama.
- **Eventos**, con el sensor, el umbral y la cantidad de lecturas que los producen. Sensores: fuerza, burbuja,
  alimentación, posición y tiempo en el estado.
- **Acciones**, armadas con bloques: cortar, frenar, mover, seguir la dosis, aliviar presión, emitir alarma, y guardar u
  olvidar el contacto. Las escritas a mano en C se pueden elegir, pero no modificar.

Nada se escribe hasta usar **Revisar y aplicar**, que muestra el diff del código, lo que falta resolver a mano, qué
comportamientos cambian y el resultado de la simulación de Core 1. Todo eso se ejecuta en una copia temporal
(necesita `gcc`). Que falle un escenario de la simulación no impide aplicar: puede ser justo lo que se quiso cambiar.

Al aplicar escribe `fsm.json`, `fsm_layout.json`, los cuatro headers y las referencias de los tests
(`fsm_expected.txt` y `EXPECTED[]` de la auditoría). No hace commits. `fsm_layout.json` guarda solo el aspecto
del diagrama: no afecta al firmware.

Lo que no hace: guards y comandos nuevos, buzzer y LED (los maneja Core 0), ni tocar `cmd_gate.c`, el simulador o el
dashboard. Las transiciones punteadas (STOP y comandos de banco) las hace `core1_main.c` fuera de la tabla.

### Simular

**Simular** ejecuta Core 1 en la PC con la FSM que está en pantalla, aplicada o no, y marca en el diagrama el estado
actual y la última transición. Permite mandar comandos, provocar fallas (línea tapada, aire, carro trabado, encoder,
finales de carrera, TMC2209), correr hasta 100 veces más rápido que el tiempo real o avanzar hasta el próximo cambio de estado.

Es el código real: `core1_main.c`, la FSM generada, el parser `cmd_dispatcher.c`, `cmd_gate.c` y el formato del log. El
motor, la mecánica, los sensores y el TMC2209 son un modelo simple (`tools/fsm_test/core1_plant.h`), y no hay red, flash,
TFT ni MQTT. Sirve para revisar la lógica; no valida tiempos, fuerzas ni dosis reales.

Si después de arrancar se cambia la FSM, hay que usar **Reiniciar** para probar el cambio.

## Diagrama para leer y compartir

```bash
python3 tools/fsm_gen/fsm_diagram.py
```

Escribe `docs/fsm_core1.html`: un solo archivo que se abre en cualquier navegador, sin instalar nada. Al tocar un estado
muestra qué hacen el motor y el TMC2209, qué sensores se miran y las salidas. Estados, transiciones, umbrales y comandos
salen de `fsm.json` y del código. Lo escrito a mano está en `fsm_notes.json`: la descripción de cada estado (`states`),
los cambios (`changes`) y los defectos conocidos (`issues`). Si falta la nota de un estado, no genera nada.

El editor no lo actualiza: hay que generarlo después de cada cambio de la FSM. `--check` falla si quedó viejo.

## Cambiar la FSM a mano

1. Editar `fsm.json`. El orden de las filas es el de evaluación.
2. Si hay un guard nuevo, o una action sin `steps`, escribir la función en `src/fsm_table.c`.
3. `python3 tools/fsm_gen/fsm_gen.py`. Si hay errores, no escribe nada.
4. Correr los tests de `tools/fsm_test`. Si el cambio es intencional: `./test_dispatch --update`, revisar
   el diff de `fsm_expected.txt` y actualizar `EXPECTED[]` en `test_fsm_audit.c`.
5. Si cambian los estados, actualizar `MQTT_CONTRACT.md`, `nodered/pump_simulator.py` y el dashboard. Si
   cambia desde qué estado se acepta un comando, revisar `src/cmd_gate.c`. El generador avisa, no lo corrige.
6. Actualizar `fsm_notes.json` (estado nuevo, cambio hecho, defecto corregido) y correr `fsm_diagram.py`.

`--check` valida y falla si los headers no están al día. `--format` además reescribe `fsm.json` con un
elemento por línea.

## Campos

- **states:** `id` se publica por MQTT, es fijo y no se reutiliza. Al borrar un estado, su número pasa a
  `retired_state_ids`. `external_entry` marca un estado al que se entra sin pasar por la tabla.
- **events:** `emitted_in` lista los únicos estados en los que `core1_main.c` emite el evento. Es una copia de sus
  condiciones: si se cambian allá, actualizarla. Sin el campo, se emite en cualquiera.
- **detectors:** `event` ocurre cuando `sensor` está sobre (`>`) o bajo (`<`) `threshold` durante `samples` lecturas
  seguidas (una cada ~10 ms). `threshold` es un número, o `contact` / `occlusion` / `occ_release` para usar el valor que se
  configura en el equipo. Se evalúa solo en los estados con una transición para ese evento, sin indicarlo aparte. Si se
  cumplen varios, gana el primero.
- **actions:** con `steps` se genera; los bloques y sus datos están en `BLOCKS` de `fsm_gen.py`. Sin `steps`, se escribe en
  C, y `moves` indica que deja el motor en movimiento: `fwd` hacia el switch de fin, `rev` hacia el de inicio.
- **global:** filas sin `from`; tienen prioridad en todos los estados salvo `ST_FAULT`.
- **transitions:** `guard` y `comment` son opcionales.

## Qué rechaza

- Quitar o modificar las 7 reglas globales de seguridad (finales de carrera, driver, atasco y plazo). Están
  escritas en `fsm_gen.py`, no en el JSON.
- Salir de `ST_FAULT` por otra vía que no sea `EV_CMD_RESET` → `ST_UNHOMED`.
- Quitar la detección de oclusión, o poner un detector en lugar de un evento de seguridad.
- Un evento de sensor que vuelve al mismo estado, o en una regla global que no lleve a `ST_FAULT`: se repetiría en
  cada ciclo y taparía la detección de atasco y de plazo vencido.
- Umbrales, distancias y velocidades fuera de rango, o más de una orden al motor en una action.
- Lanzar un movimiento, o dejar el motor en marcha, hacia un estado que no atiende `iEV_TARGET_REACHED`.
- Seguir una dosis, pasar al tramo siguiente o entrar en KVO sin su condición (`NEEDS_GUARD` de `fsm_gen.py`).
- Infundir (`ST_DISPENSING`, `ST_KVO`) sin atender la oclusión.
- Filas que nunca se ejecutarían, estados sin salida, nombres inexistentes, ids repetidos o renumerados.
- Borrar un estado o evento que el código C todavía usa.

Además avisa, sin impedirlo, cuando una fila no se va a ejecutar porque el evento no se emite en ese estado o
porque `cmd_gate.c` rechaza el comando, y cuando falta un estado en el contrato MQTT o el simulador.

Si se cambian estas validaciones, correr `python3 tools/fsm_gen/test_fsm_gen.py`. Si se
cambia el editor, `python3 tools/fsm_gen/test_fsm_editor.py`.
