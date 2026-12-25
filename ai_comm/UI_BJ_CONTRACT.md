# Contrato UI — Módulo BJ (TFT + Touch)

Documento de referencia de la interfaz local (pantalla táctil) en Core 0.

**Última actualización:** 2026-12-23. Describe lo implementado; lo no implementado está marcado como tal.

---

## Hardware y librerías

| Elemento | Valor |
|---|---|
| Display | 480×320, controlador **ST7796**, SPI0 a 20 MHz (`src/display_driver.c`) |
| Touch | Resistivo tipo XPT2046, SPI0 compartido con el display (`src/touch_driver.c`) |
| Gráficos | **LVGL 8.4** (submódulo `lvgl/`), configuración en `headers/lv_conf.h` |
| Diseño de pantallas | **EEZ Studio**; código generado en `ui/`, proyecto en `lib/tft_touch_module/02.EEZ Studio/` |
| Color / memoria LVGL | 16 bits / 96 KB; buffer de dibujo de 40 líneas |
| Encoder rotativo | Driver presente, **deshabilitado** (`encoder_driver_init()` comentado) |
| Teclas físicas | Ver PCAL9555 en `pinout.txt`; **no conectadas a la UI** |

Pines: SCK GP18, MOSI GP19, MISO GP16, CS GP17, DC GP15, RST GP20, BL GP22, TP_CS GP21, TP_INT GP14.

> Los pines definidos en `src/encoder_driver.c` (GP10, GP11, GP12) chocan con los finales de
> carrera y el bus I2C0. Hay que reasignarlos antes de habilitar el encoder.

Todo el código TFT se compila con `ENABLE_TFT` (definido en `CMakeLists.txt`).

---

## Arquitectura

```
task_tft (Core 0)
 ├─ modulo_tft_run_once(): lv_tick_inc(5) · lv_timer_handler() · ui_tick()
 │     └─ touch_read_cb()  → LVGL → callbacks action_*() (src/ui_actions.c)
 │                                      └─ cmd_dispatch_string(cmd, CMD_SRC_HMI, -1)
 └─ ui_state_get_snapshot() → barra de progreso y medidor de oclusión

Broker ── g_hmi_q ──► task_hmi_consumer ──► ui_state_update_from_system_event()
```

- **UI → bomba:** los callbacks de LVGL envían comandos string por `cmd_dispatch_string()`,
  igual que CLI y MQTT. No existe `pump_hmi_execute()` ni `pump_hmi.c`.
- **Bomba → UI:** `ui_state_get_snapshot()` (protegido por mutex).
- La UI no decide si una acción es válida: lo decide `cmd_gate` según el estado FSM.

---

## Tareas

| Tarea | Prioridad | Stack | Período | Estado |
|---|---|---|---|---|
| `TFT` | `tskIDLE_PRIORITY + 2` | 2048 words (8 KB) | 5 ms | Activa |
| `HmiCons` | 2 | 512 words | Por evento | Activa |
| `UI_Input` | `tskIDLE_PRIORITY + 3` | 512 words | 10 ms | **Vacía** (solo un TODO) |

`dispatch_to_ui()` en `hmi_consumer.c` todavía tiene todos sus casos vacíos (`TODO`):
**no hay banners de alarma en pantalla**.

---

## Acciones de la UI → comandos

| Callback | Comando enviado |
|---|---|
| `action_btn_home` | `stop_imm`, espera reposo y luego `fsm_home,<vel>` |
| `action_btn_search` | `fsm_search,<FSM_SEARCH_VELOCITY_UMS>` |
| `action_reanudar_infusion` | `fsm_dispense,<um>,<um/s>` (si no está dispensando) |
| `action_reanudar_infusion` durante `ST_DISPENSING` | `pause` |
| `action_stop_infusion` | `stop` |
| `action_reanudar_infusion` en modo KVO | `fsm_kvo` (usa el caudal de `config_kvo`) |

La pantalla de infusión muestra «KVO al terminar: SI/NO» con el caudal configurado, o «KVO EN CURSO». La etiqueta se crea en
`ui_actions.c`, no en EEZ Studio. El KVO al terminar se configura por CLI o MQTT (`config_kvo`): la TFT todavía no tiene cómo.

### ⚠️ Defecto conocido: la pausa no funciona
`cmd_dispatcher.c` no reconoce `pause`: responde `unknown_cmd` y **el motor sigue**.

---

## Cola `UIEvent_t` (definida, sin uso efectivo)

`headers/ui_events.h` define `UIEvent_t`, `ui_event_queue` (16 elementos) y `ui_event_send()`,
pensados para teclas, encoder y touch. Hoy `task_ui_input` no produce eventos, así que la cola
queda vacía; el touch llega a LVGL directamente por su driver de entrada. El header es la
definición vigente de esos tipos.

---

## Thread safety

| Recurso | Escritura | Lectura | Mecanismo |
|---|---|---|---|
| `UIState_t` | `task_hmi_consumer` | `task_tft` | Mutex en `ui_state.c` |
| LVGL y SPI0 (display + touch) | `task_tft` | `task_tft` | Uso exclusivo de una sola tarea |
| ADC de fuerza (valor crudo) | Core 1 | `task_tft` vía `core1_get_occlusion_adc_raw()` | Lectura de una variable de 16 bits |

`ui_state.c` también llama a `cmd_gate_update_fsm_state()`, lo que contradice la regla
invariante 4 de `CLAUDE_CODE_CONTEXT.md` (debe hacerlo solo el broker). **Pendiente de corregir.**

---

## Pendiente

- Comando de pausa reconocido por el dispatcher.
- Banners de alarma en `hmi_consumer.c`.
- Teclas físicas (PCAL9555) y encoder rotativo hacia la UI.
- Calibración táctil persistida (hoy los límites están fijos en `touch_driver.c`).
