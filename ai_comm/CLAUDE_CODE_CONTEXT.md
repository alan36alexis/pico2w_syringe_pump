# Contexto de Arquitectura — Bomba de Infusión a Jeringa IoT

> **Propósito:** Este documento es el punto de entrada para **cualquier asistente LLM**
> (Claude, GPT, Gemini, u otro) que trabaje sobre este repositorio. Resume la arquitectura,
> los flujos de datos y las **reglas invariantes** que deben respetarse en cada cambio,
> sin necesidad de leer todo el código.
>
> **Leer completo antes de tocar cualquier archivo.** La sección 9 (Reglas invariantes)
> es de cumplimiento obligatorio: un cambio que las viole se considera incorrecto aunque compile.

**Última actualización:** 2026-12-25 (rama `main`)

---

## 1. Proyecto

**Nombre:** Bomba de Infusión a Jeringa con Monitoreo y Control IoT
**Institución:** UTN FRA — Proyecto Final, Ingeniería Electrónica
**Equipo:** Beherens Braian, Fernandez Pablo, Gallo Alejandro, Velazquez Alan
**Normas de referencia:** IEC 60601-2-24 (bombas de infusión), IEC 62304 (software), IEC 60601-1-8 (alarmas)

Sistema embebido sobre Raspberry Pi Pico 2W (RP2350) que controla una bomba jeringa de
precisión con motor PAP (NEMA 17 + reductora + driver TMC2209), encoder de posición,
sensor de fuerza para detección de oclusión, sensor óptico de burbuja, expansor I2C PCAL9555, display TFT táctil, y conectividad
IoT vía MQTT/WiFi con dashboard en Node-RED.

| Capa | Tecnología |
|------|-----------|
| MCU | RP2350 (Pico 2W), dual-core: FreeRTOS v11 (Core 0) + baremetal (Core 1), Pico SDK v2.2.0 |
| Motor | TMC2209 por UART, pulsos por PIO, perfiles trapezoidales 2 segmentos por DMA |
| Encoder | Cuadratura por PIO (semi-lazo cerrado de posición) |
| HMI local | TFT 4" ST7796 + touch, LVGL 8.4 con pantallas EEZ Studio (`ui/`) — gated por `ENABLE_TFT` |
| IoT | MQTT sobre lwIP (CYW43), broker Mosquitto, dashboard Node-RED + Dashboard 2.0 |
| Persistencia | Flash interna (sector raw con magic + suma de bytes); littlefs planificado |
| Simulador | `nodered/pump_simulator.py` (Python + paho-mqtt), entorno Docker completo en `docker/` |

---

## 2. Layout del repositorio

```
src/                    ← .c del firmware
  main.c                ← entry: system_queues_init() → lanza Core 1 → arranca FreeRTOS
  core0_main.c          ← creación de tareas FreeRTOS, CLI, Wi-Fi, TFT, SysMon
  core1_main.c          ← loop baremetal: polling sensores/LSW, inyección de eventos, FSM
  fsm_table.c           ← FSM table-driven de Core 1 (actions, guards, dispatcher y policy)
  fsm_detect.c          ← sensores → eventos de la FSM, según los detectores de fsm.json
  cmd_dispatcher.c      ← parser único de comandos string (CLI/MQTT/HMI)
  cmd_gate.c            ← validación FSM de acciones de bomba (único acceso a Core 1)
  crosscore_cmd.c       ← cola de comandos Core 0 → Core 1 (queue_t del SDK)
  crosscore_logger.c    ← filtro de categorías de log + helpers de emisión de Core 1
  event_broker.c        ← tarea broker: drena colas de eventos y hace fanout a consumers
  system_queues.c       ← definición de todas las colas de eventos
  serial_consumer.c     ← consumer: eventos → printf (tabla de lookup de strings)
  mqtt_consumer.c       ← consumer: eventos → publicaciones MQTT multi-rate
  hmi_consumer.c        ← consumer: eventos → ui_state / LVGL (no-op sin ENABLE_TFT)
  mqtt_client.c         ← cliente MQTT lwIP, colas TX (crítica y telemetría) y RX, LWT, cmd/ack
  mqtt_envelope.c       ← parser de comandos MQTT (lógica pura, test en tools/mqtt_test)
  mqtt_topics.c         ← accessors de tópicos bj/{id}/... (sin literales en el código)
  config_manager.c      ← persistencia SystemConfig_t en flash (magic + checksum)
  syringe_pump_api.c    ← modelo clínico: PumpContext_t, conversión mL/h ↔ um/s
  closed_loop.c         ← corrección de posición por encoder durante dispensado
  encoder_watch.c       ← Layer 2: detecta que el encoder no acompaña al motor (lógica pura)
  ui_state.c / ui_events.c ← estado compartido y eventos de la UI TFT
  ui_actions.c          ← callbacks de la UI (EEZ) → cmd_dispatch_string()
  ModuloTFT.c, display_driver.c, touch_driver.c, encoder_driver.c ← hardware de la UI
  i2c_bus.c, pcal9555.c, io_expander.c ← bus I2C0 y expansor PCAL9555
  system_diag.c         ← diagnóstico periódico (memoria, Wi-Fi, descartes MQTT)
  mock_pcal9555.c       ← emulación del expansor si no responde
  power_manager.c       ← encendido (latch OFF_CNTL), monitoreo de VBUS y apagado
  power_logic.c         ← umbrales de batería y pulsador (lógica pura, testeable en host)
  test_modes.c          ← modos de prueba de banco
headers/                ← TODOS los .h del firmware (no hay headers en src/)
  fsm_states.h, fsm_rows.h, fsm_detectors.h, fsm_actions.h ← GENERADOS desde tools/fsm_gen/fsm.json
  system_events.h       ← SystemEventID_t, DTOs, SystemEvent_t, CORE1_EMIT
  system_queues.h       ← colas + CORE0_EMIT
  system_config.h       ← constantes de hardware y clínicas (#define centralizados)
  ...(un .h por cada .c de src/)
lib/
  tmc2209/              ← driver TMC2209 (UART + PIO)
  honeywell/            ← driver SPI Honeywell (no se compila; reemplazado por sensor analógico)
  tft_touch_module/     ← submódulo git: proyecto EEZ Studio y firmware original de la UI
ui/                     ← código generado por EEZ Studio
eez/, lvgl/, freertos/  ← librerías
ai_comm/                ← contexto, contratos, pinout y TODO (leer primero)
tools/fsm_gen/          ← fsm.json (única fuente de estados, transiciones y detectores), su generador, el editor visual y el del diagrama
docs/fsm_core1.html     ← GENERADO: diagrama de la FSM para leer y compartir (fsm_diagram.py)
tools/fsm_test/         ← tests de la FSM y simulación de Core 1, compilables en host (sin Pico SDK)
tools/power_test/       ← test de la lógica de energía, compilable en host
docker/                 ← mosquitto + Node-RED + simulador (desarrollo offline)
nodered/                ← pump_simulator.py (los flows están en docker/)
```

**Documentos de contrato (carpeta `ai_comm/`) — consultarlos antes de tocar el área correspondiente:**

| Documento | Área |
|---|---|
| `MQTT_CONTRACT.md` | Tópicos, esquemas JSON, QoS, envelope cmd/ack |
| `MEMORY_CONTRACT.md` | Layout de flash, SystemConfig_t, reglas de escritura |
| `UI_BJ_CONTRACT.md` | Integración TFT/touch/encoder/teclas en Core 0 |
| `TODO_notes.txt` | Backlog priorizado y decisiones descartadas |

---

## 3. Arquitectura dual-core (fundamento de todo el diseño)

```
Core 0 ── FreeRTOS ──  WiFi/MQTT · CLI · Event Broker · Consumers · Config · TFT
              │                                    ▲
   crosscore_cmd_queue (comandos ↓)     g_crosscore_event_q (eventos ↑)
              │         [ambas: queue_t del Pico SDK, lock-free, no bloqueantes]
              ▼                                    │
Core 1 ── Baremetal ──  FSM motion · Motor PAP/DMA · Encoder PIO · ADC fuerza/burbuja · LSW
```

**Razón de diseño:** Core 1 opera con plazos de microsegundos (perfiles de velocidad,
seguridad ante sobrepresión). `printf()` y cualquier primitiva que comparta spinlocks
con el driver CYW43 pueden bloquear Core 1 un tiempo impredecible. Por eso **Core 1
jamás imprime ni llama servicios de Core 0**: solo emite eventos por cola no-bloqueante
y recibe comandos por cola no-bloqueante.

---

## 4. Core 1 — FSM table-driven (`fsm_table.c`)

La FSM de movimiento **no es un switch**: son dos tablas de transiciones + una política
por defecto. Estados, eventos y filas se definen en `tools/fsm_gen/fsm.json`; `fsm_gen.py` los valida y
genera `fsm_states.h`, `fsm_rows.h`, `fsm_detectors.h` y `fsm_actions.h` (ver `tools/fsm_gen/README.md`).

```
fsm_dispatch(ctx, state, event):
  1. GLOBAL[]        — filas con from == ST_COUNT ("cualquier estado"). Prioridad máxima
                       (LSW hit, fault, stall, timeout). Se SALTEA si state == ST_FAULT.
  2. TRANSITIONS[]   — primera fila con (from == state, trigger == event, guard OK).
                       La action se ejecuta ANTES del cambio de estado.
  3. fsm_default_policy() — celda no cubierta → hoy siempre POL_IGNORE (stub).
                       POL_ILLEGAL → ST_FAULT está previsto, sin implementar.
                       No existe el "default: break" silencioso.
```

- **`FsmCtx_t`** (en `fsm_table.h`): todo el estado mutable que actions/guards pueden tocar.
  `core1_main.c` lo puebla antes de cada `fsm_dispatch()` (snapshot de encoder,
  `motor_is_moving`, payload del comando). Las actions **no acceden al hardware PIO
  directamente**: leen el ctx.
- **Estados principales:** UNHOMED → HOMING → RELEASING_LSW_START → READY_AT_HOME →
  SEARCHING_SYRINGE → SYRINGE_ENGAGED → DISPENSING → DISPENSE_COMPLETED o KVO; ramas de
  oclusión (OCCLUSION_STOPPING/RELEASE/PAUSED), calibración (CALIB_SEEK_START/END),
  frenado en LSW (BRAKING_LSW_START/END), SEARCHING_EOT/END_OF_TRAVEL, y ST_FAULT.
- **Infusión (`dispense_plan.h`):** `FsmCtx_t.plan` guarda hasta 5 tramos y cada uno apunta a la posición acumulada, así el error no
  se suma. Con `iEV_TARGET_REACHED` decide un guard: tramo siguiente, KVO (`kvo_enabled`) o fin. `fsm_clear_infusion()` borra
  todo en STOP, reset, falla y final de carrera: ninguna salida anormal puede terminar en KVO.
- **Freno:** `fsm_brake()` corta los pulsos sin rampa en `nsteps` o por debajo de `BRAKE_RAMP_MIN_VELOCITY_UMS`: el driver frena recién
  al vaciar sus dos búferes, y a caudal de KVO eso tarda minutos.
- **Capas de detección de falla (safety):**
  - *Layer 1* — completitud espacial: LSW físicos delimitan el recorrido.
  - *Layer 2* — el encoder no acompaña al motor (`encoder_watch.c`) → `iEV_ENCODER_STALL`. La ventana se mide en
    distancia (25 µm al arrancar, 5 µm en marcha) para que valga a cualquier caudal. Se arma desde el inicio del
    movimiento y exige avance real: con un solo canal la cuenta oscila y no cuenta como avance. La corrección de
    lazo cerrado emite el mismo evento si falta más de la mitad del recorrido: repetirlo duplicaría la dosis.
  - *Layer 3* — deadline derivado: `deadline_ms = K × t_nominal + piso` (con tope de `DEADLINE_MAX_NOMINAL_MS`); vencido → `iEV_TIMEOUT`.
  - **StallGuard del TMC2209 NO es mecanismo de seguridad** (poco confiable a baja
    velocidad); queda solo como telemetría diagnóstica opcional.
- **Error del TMC2209** (`drv_err` / `uv_cp`): `core1_main.c` despacha `iEV_ENCODER_FAULT` apenas lee GSTAT → `ST_FAULT`, y
  emite `EV_ALARM_DRV_FAULT`.
- **Sensores (`fsm_detect.c`):** los detectores de `fsm.json` convierten fuerza, burbuja, alimentación, posición y tiempo en
  eventos. Se evalúan solo en los estados con una transición para ese evento. Prioridad dentro de un ciclo: final de
  carrera, sensor, comando. Los finales de carrera, el encoder y el TMC2209 no son detectores: quedan en `core1_main.c`.
- **Actions por bloques:** las que tienen `steps` en `fsm.json` se generan en `fsm_actions.h` y llaman a los `do_*` de
  `fsm_table.c`. Las demás se escriben a mano.
- **Dead-time de reversa en LSW:** tras frenar contra un final de carrera, el release
  en dirección opuesta se difiere `LSW_REVERSAL_DEAD_TIME_MS` (200 ms) vía
  `fsm_service_release_deadtime()`; se auto-cancela si la FSM sale del estado RELEASING.
- **Auditoría de cobertura (trazabilidad IEC 62304):** `tools/fsm_test/test_fsm_audit.c` recorre
  en la PC la matriz completa ST_COUNT × EV_COUNT de las tablas reales y la compara con
  `EXPECTED[]`. No corre en el firmware. **Que pase es criterio de build** para cualquier
  commit que toque la tabla.
- **Referencia de posición:** el encoder se resetea SOLO en boot, `CMD_ENC_RESET` y hit
  de LSW_START. STOP no resetea el encoder. `position_known` indica si la cuenta está referida a LSW_START; sin eso el
  avance hacia un switch se informa como `PROGRESS_UNKNOWN` (`fsm_progress_pct()`). La calibración punta-a-punta persiste
  `calibrated_max_encoder_count` en flash y se recarga en boot.

---

## 5. Core 0 — FreeRTOS

Tareas creadas en `core0_main.c` (y por los `*_start()` de cada módulo):

| Tarea | Rol | Prioridad |
|---|---|---|
| `EvBroker` | Drena colas de eventos y hace fanout a consumers | 4 (la más alta) |
| `Power` | Enclava la alimentación al arrancar (antes que todo), monitorea VBUS y ejecuta el apagado | 5 en el arranque, luego 3 |
| `Init` | Config desde flash, restaura calibración, arranca red | 2 |
| `MQTT_Task` / `MQTT_Rx` | Conexión/keepalive MQTT · recepción y despacho de comandos | 2 |
| `CLI` | Consola serial → `cmd_dispatch_string()` | 1 |
| `SerialCons` | Consumer serial | 1 |
| `MqttCons` / `HmiCons` | Consumers MQTT y HMI | 2 |
| `IO_Expander` / `MockPCAL` | Sondeo del PCAL9555 o su emulación | 1 |
| `CmdExample` | Inicializa `syringe_pump_api` (prueba interna) | 1 |
| `SysDiag` | Emite memoria, señal Wi-Fi y descartes MQTT cada 5 s | 1 |
| `SysMon` | Salud del sistema (deshabilitado: `ENABLE_SYS_HEALTH_MONITOR` comentado) | 1 |
| `Blinky`, `WiFi_Keepalive` | Housekeeping | 1 |
| `UI_Input`, `TFT` | Solo con `ENABLE_TFT`: `TFT` renderiza y lee el touch; `UI_Input` está vacía | 2–3 |

---

## 6. Sistema de eventos EDA pub-sub (logging y telemetría)

Toda notificación del sistema (sensores, FSM, red, alarmas, salud) viaja como
`SystemEvent_t` (**máx. 64 bytes**, `_Static_assert` lo garantiza) por colas hacia un
**broker central** que la replica a consumers independientes.

```
Core 1 ── CORE1_EMIT ──► g_crosscore_event_q (queue_t SDK, cap. 32) ──┐
                                                                      ├─► task_event_broker ──► fanout
Core 0 ── CORE0_EMIT ──► g_core0_event_q (FreeRTOS, cap. 24) ─────────┘        │
                                                                               ├─► g_serial_q → serial_consumer (printf)
                                                                               ├─► g_mqtt_q   → mqtt_consumer (publish multi-rate)
                                                                               └─► g_hmi_q    → hmi_consumer (TFT; NULL sin ENABLE_TFT)
```

- **IDs por dominio** (`headers/system_events.h`): TMC `0x01xx`, sensores `0x02xx`,
  motor `0x03xx`, red `0x04xx`, app/FSM `0x05xx`, **alarmas `0x06xx`**, energía `0x07xx`,
  sistema `0x08xx`. Payload = unión de DTOs tipados (`DtoMotion_t`, `DtoAlarm_t`, ...).
- **Sin strings por colas** — única excepción: `DtoDebugStr_t` (56 bytes) para
  `EV_DBG_STRING` de Core 1.
- **Timestamps:** Core 1 emite con `timestamp_ms = 0` y el broker lo sella al recibir;
  Core 0 sella al emitir (`CORE0_EMIT`).
- **El broker es un router uniforme:** no interpreta contenido ni prioridades. Los
  consumers filtran/priorizan por su cuenta (`EV_IS_ALARM(id)`).
- **Los eventos de alarma son notificaciones, NO señales de control.** La acción de
  seguridad (frenar motor, cambiar estado) ya ocurrió en Core 1 / FSM antes de emitir.
- **Log serie:** toda línea sale por `log_vline()` (`serial_consumer.c`), que aplica el filtro. Se llega
  por evento, por `serial_log()` (Core 0) o por `LOG_DEBUG("[TAG]: ...")` (Core 1, máx. 55 caracteres).
  Solo pares `clave=valor`, claves cortas, sin unidades ni `\n`. No usar `printf()` para log.
- **Emisión no-bloqueante siempre:** si la cola está llena, el evento se descarta en
  silencio (aceptable para logging; jamás bloquear al emisor).
- `broker_side_effects()` en `event_broker.c` es el único lugar para efectos colaterales
  de eventos (hoy: actualizar espejo FSM y posición del cmd_gate, `Pump_UpdatePressure`, muestras para
  `power_manager`, flag de calibración dirty).
- **Huecos actuales:** nadie emite `EV_APP_SESSION_*`, `EV_ALARM_OCCLUSION`
  ni `EV_ACT_PRESSURE` (la presión sale de `EV_HW_CORE1_STATUS`).

---

## 7. Pipeline de comandos (una sola vía de entrada a Core 1)

```
CLI (task_cli) ─────────┐
MQTT (mqtt_client.c) ───┼──► cmd_dispatch_string(str, src, cid)   [cmd_dispatcher.c]
TFT (ui_actions.c) ─────┘         │  parseo único + emite EV_APP_CMD_EXECUTED
                                  ▼
                        cmd_gate_execute(action, p1, p2)          [cmd_gate.c]
                                  │  valida contra espejo del estado FSM de Core 1
                                  ▼
                        cmd_send_*()  →  crosscore_cmd_queue      [crosscore_cmd.c]
                                  ▼
                        Core 1: pop → evento EV_CMD_* → fsm_dispatch()
```

Reglas del pipeline:
- `cmd_dispatch_string()` es el **único parser** de comandos string, para todas las
  interfaces. Retorna `{accepted, reason}` ("ok" | "invalid_state" | "bad_format" |
  "unknown_cmd" | "queue_full" | "exceeds_travel") — el llamador arma su ACK (MQTT usa el `cid`).
- `cmd_gate_execute()` es el **único punto que encola acciones de bomba** hacia Core 1.
  Mantiene un espejo del estado FSM (`s_fsm_state`) actualizado **exclusivamente** por
  el broker al recibir `EV_APP_FSM_STATE`.
- `cmd_gate_start_dispense()` valida la dosis entera (tramos y recorrido que queda) antes de encolarla y dice por qué la rechaza. La
  posición la actualiza solo el broker, con `cmd_gate_update_position()`.
- `config_kvo` no es una acción de bomba: `Pump_SetKvo()` la guarda y la manda a Core 1 en um/s; también al cambiar de jeringa.
- **STOP / STOP_IMM nunca se validan contra el estado FSM** (invariante de seguridad);
  se chequean primero en el dispatcher (`stop_imm` antes que `stop` por el prefijo). Ambos encolan
  `CMD_STOP_IMMEDIATE`; `CMD_STOP_MOTOR` (con rampa) solo lo usa `Pump_Stop()`. En Core 1 los dos descartan los
  movimientos pedidos antes, la calibración y el plazo pendientes, y la salida automática del final de carrera.
- Comandos de bajo nivel (`home_start`, `nsteps`, fallback `target,vel`) y de
  configuración/red bypasean el gate — son para banco de pruebas, no para operación clínica.
- Para agregar una **nueva interfaz** (ej. BLE): crear su consumer/parser y terminar en
  `cmd_dispatch_string()` o `cmd_gate_execute()`. Nada más.
- Para agregar una **nueva acción FSM**: valor en `PumpAction_t` → case con validación en
  `cmd_gate_execute()` → `cmd_send_*()` en `crosscore_cmd.c/.h` → evento `EV_CMD_*` en
  `fsm.json` → filas en `fsm.json` → `fsm_gen.py` → actualizar los tests de la FSM.

---

## 8. MQTT (resumen — contrato completo en `MQTT_CONTRACT.md`)

Identidad: `device_id` formato `bj-XXXXXXXX` derivado del chip ID, persistido en
`SystemConfig_t`. Tópicos solo vía accessors de `mqtt_topics.h` — **prohibido hardcodear
strings de tópicos**.

```
bj/{id}/status      QoS 1  retain 1   online/offline + LWT
bj/{id}/cmd         QoS 1             envelope {"cid":N,"cmd":"..."} (texto plano solo para stop)
bj/{id}/cmd/ack     QoS 1             {"cid":N,"result":"accepted"|"rejected","reason":"..."}
bj/{id}/state       QoS 1  retain 1   {"fsm_state":N} — por transición y al conectar
bj/{id}/setup       QoS 1  retain 1   jeringa, recorrido y acople — pendiente en el firmware (solo simulador)
bj/{id}/event       QoS 1             transiciones FSM {"type":"state","from":N,"to":N}
                                      alarmas ("bub", "drv", "bat", "mains")
                                      e info de apagado (power_off_*)
bj/{id}/telemetry/realtime  QoS 0     hardware (500 ms)                       ┐ publicados por
bj/{id}/telemetry/session   QoS 0     clínico: volumen, caudal, presión (1 s) │ mqtt_consumer
bj/{id}/telemetry/diag      QoS 0     memoria, Wi-Fi, descartes, TMC (5 s)    ┘
```

Payloads de comandos = los mismos strings de la CLI (ver tabla del README).
`MQTT_MAX_PAYLOAD = 384`. Telemetría vía `mqtt_client_publish()`; estado, eventos y ACK vía
`mqtt_client_publish_critical()`, con cola propia que la telemetría no desplaza.

---

## 9. REGLAS INVARIANTES (obligatorias para cualquier LLM/desarrollador)

1. **Core 1 jamás llama `printf()`** ni primitivas bloqueantes compartidas con Core 0.
   Toda salida de Core 1 = `CORE1_EMIT(...)` (o `LOG_DEBUG` que lo envuelve).
2. **Toda comunicación entre cores va por las dos colas existentes** (`crosscore_cmd_queue`
   hacia Core 1, `g_crosscore_event_q` hacia Core 0). No crear otros canales ni variables
   compartidas sin sincronización explícita y justificada.
3. **Ningún módulo escribe en `crosscore_cmd_queue` directamente** salvo `crosscore_cmd.c`.
   Las acciones de bomba entran solo por `cmd_gate_execute()`; los comandos string solo
   por `cmd_dispatch_string()`.
4. **`cmd_gate_update_fsm_state()` se llama SOLO desde `event_broker.c`** — nunca desde
   consumers de interfaz.
5. **STOP siempre se acepta**: ningún cambio puede condicionar STOP/STOP_IMM al estado FSM.
6. **La FSM se modifica solo por tablas** (`GLOBAL[]`, `TRANSITIONS[]`,
   `fsm_default_policy()`), nunca reintroduciendo switches. Las tablas se editan en
   `tools/fsm_gen/fsm.json`, no en los headers generados. Tras cualquier cambio: los tests de
   `tools/fsm_test` deben actualizarse y pasar.
7. **Las actions/guards de la FSM no tocan hardware directamente**: leen/escriben
   `FsmCtx_t`; `core1_main.c` es quien puebla el ctx y toca PIO/DMA.
8. **`sizeof(SystemEvent_t) ≤ 64`** — al agregar un DTO, respetar el `_Static_assert`.
   Nada de `char[]` en DTOs (excepción existente: `DtoDebugStr_t`).
9. **Emisión de eventos siempre no-bloqueante** (drop silencioso si la cola está llena).
   El broker no interpreta eventos; efectos colaterales solo en `broker_side_effects()`.
10. **`system_queues_init()` debe ejecutarse antes de `multicore_launch_core1()`**
    (orden en `main.c` — no alterar).
11. **Escrituras a flash** (`config_manager_save`): solo con motor detenido, con
    multicore lockout + IRQs off. Layout según `MEMORY_CONTRACT.md` — no inventar offsets.
12. **Tópicos MQTT solo vía `mqtt_topics.h`**; esquemas JSON según `MQTT_CONTRACT.md`.
    No reintroducir tópicos legacy `syringe_pump/*`.
13. **Credenciales (SSID/pass WiFi) no se emiten por eventos ni MQTT** (solo
    `config_info` local por serial).
14. **Código TFT/HMI siempre gated por `ENABLE_TFT`**; los módulos deben ser no-op si
    `g_hmi_q == NULL`. Nada de lógica de display ni de protocolo de red en cmd_gate.
15. **Headers en `headers/`, fuentes en `src/`**; todo archivo nuevo se agrega a
    `CMakeLists.txt`. Constantes de hardware/clínicas centralizadas en `system_config.h`
    (no magic numbers en el código).
16. **StallGuard no se usa como mecanismo de seguridad** — la seguridad de movimiento es
    Layers 1–3 (sección 4). No "optimizar" eliminando esas capas.
17. **Git lo maneja el usuario**: no hacer commits, pushes ni cambios de rama salvo
    pedido explícito.
18. **Features descartadas — no reintroducir:** finales de carrera virtuales
    (`fsm_virtual_lsw`), perfiles S-curve, `task_logger` monolítico.

---

## 10. Testing

**Auditoría de la FSM** (`tools/fsm_test/test_fsm_audit.c`): compila el `fsm_table.c` real con los
headers mínimos de `stubs/`. Falla si cambia la cobertura de una celda (estado, evento), si queda una
sin clasificar o si un estado de espera pierde su salida a `ST_FAULT`. Si el cambio es intencional,
actualizar `EXPECTED[]` en el mismo commit.

```bash
cd tools/fsm_test
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_audit test_fsm_audit.c -lm && ./test_audit
```

**Comportamiento de la FSM** (`tools/fsm_test/test_fsm_dispatch.c`): ejecuta el `fsm_dispatch()` real para
cada estado, evento y combinación de condiciones, y compara destino, órdenes al motor y cambios de contexto
con `fsm_expected.txt`. Si el cambio es intencional, `./test_dispatch --update` y revisar el diff.

```bash
cd tools/fsm_test
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_dispatch test_fsm_dispatch.c -lm && ./test_dispatch
```

**Golden test de la FSM** (`tools/fsm_test/`): compara `fsm_golden.h` con una réplica del switch
anterior. No compila `fsm_table.c`; las tablas reales las cubren los dos tests anteriores.

```bash
cd tools/fsm_test
gcc -Wall -Wextra -o test_golden test_fsm_golden.c && ./test_golden
```

**Detectores** (`test_fsm_detect.c`) y **simulación de Core 1** (`test_core1_sim.c`): el primero prueba `fsm_detect.c` con
una tabla propia. La segunda ejecuta el `core1_main()` real con motor, encoder, sensores y TMC2209 simulados, y comprueba
la dosis entregada, la reacción a fallas y que STOP deje el motor detenido. Si cambia un flujo a propósito, actualizar sus
escenarios. El modelo del equipo está en `core1_plant.h`; lo comparte `core1_live.c`, la simulación interactiva del editor.

```bash
cd tools/fsm_test
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_detect test_fsm_detect.c && ./test_detect
gcc -Wall -Wextra -DENABLE_FSM_TABLE -Istubs -I../../headers -I../../lib/tmc2209 -o test_sim test_core1_sim.c \
  ../../src/{core1_main,fsm_table,fsm_detect,closed_loop,encoder_watch,crosscore_logger}.c -lm && ./test_sim
```

Los cinco son obligatorios tras cualquier cambio en `fsm.json`, `fsm_table.c` o `core1_main.c`, junto con
`python3 tools/fsm_gen/fsm_gen.py --check`. Si cambia la FSM, actualizar también `fsm_notes.json` y correr
`python3 tools/fsm_gen/fsm_diagram.py`. Si se tocan las validaciones del generador:
`python3 tools/fsm_gen/test_fsm_gen.py`; si se toca el editor, `python3 tools/fsm_gen/test_fsm_editor.py`.

**Test de la lógica de energía** (`tools/power_test/`), obligatorio al tocar `power_logic.c` o sus
umbrales en `system_config.h`:

```bash
cd tools/power_test
gcc -Wall -Wextra -I../../headers -o test_power test_power_logic.c ../../src/power_logic.c -lm && ./test_power
```

**Parser de comandos MQTT** (`tools/mqtt_test/`): correrlo tras tocar `mqtt_envelope.c`; el comando está en el encabezado del archivo.

**Entorno de integración sin hardware:** `cd docker && docker compose up` levanta
Mosquitto + Node-RED + simulador Python (`bj-deadbeef`). Ver sección Docker del
`MQTT_CONTRACT.md` y `docker/flows_bomba.json`.

No hay CI configurado: el criterio de "verde" es build limpio del firmware + tests
de la FSM pasando.

---

## 11. Estado actual y trabajo pendiente

- **Rama principal:** `main` (integra EDA, FSM table-driven, MQTT multi-rate y la UI TFT).
- **Backlog priorizado y decisiones descartadas:** ver `TODO_notes.txt` (mantenerlo
  actualizado al completar o descartar items).
- **Defectos conocidos (verificados en código, sin corregir):**
  1. La pausa desde la TFT envía `pause`, que el dispatcher no reconoce: el motor sigue.
  2. La burbuja emite `EV_ALARM_BUBBLE` pero la FSM no la procesa: el motor no se detiene.
  3. Sesión clínica y alarma de oclusión no llegan al broker.
  4. `ui_state.c` llama a `cmd_gate_update_fsm_state()` (viola la regla invariante 4).
- **Sin validar en hardware:** la gestión de energía (`TODO_notes.txt`, sección 7), la dosis en tramos y el KVO.

---

## 12. Convenciones de trabajo

- **Idioma:** comentarios y docs mezclan español e inglés — mantener el estilo del
  archivo que se edita. Mensajes de commit en inglés, formato convencional
  (`feat(fsm): ...`, `fix(mqtt): ...`, `refactor: ...`).
- **Documentar decisiones:** si un cambio altera un contrato (tópicos, layout de flash,
  tabla FSM, DTOs), actualizar el `.md` de contrato correspondiente **en el mismo cambio**.
- **Compilación firmware:** CMake + Pico SDK v2.2.0 (toolchain ARM), tareas de VSCode ya
  configuradas en `.vscode/`. El test de host se compila aparte (sección 10).
- Ante ambigüedad entre este documento y el código: el código manda; reportar la
  discrepancia y actualizar este documento.
