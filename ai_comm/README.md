# ai_comm — Contexto, contratos y backlog

Documentación que todo agente o desarrollador debe consultar antes de cambiar el proyecto.

| Documento | Contenido | Consultarlo al tocar |
|---|---|---|
| [CLAUDE_CODE_CONTEXT.md](CLAUDE_CODE_CONTEXT.md) | Arquitectura y **reglas invariantes** (sección 9) | Siempre |
| [MQTT_CONTRACT.md](MQTT_CONTRACT.md) | Tópicos, esquemas JSON, QoS, cmd/ack | MQTT, simulador, dashboard |
| [MEMORY_CONTRACT.md](MEMORY_CONTRACT.md) | Layout de flash y `SystemConfig_t` | Persistencia y configuración |
| [UI_BJ_CONTRACT.md](UI_BJ_CONTRACT.md) | Pantalla táctil, LVGL/EEZ, comandos de la UI | TFT y UI |
| [pinout.txt](pinout.txt) | Pines del micro y del PCAL9555 | Hardware y periféricos |
| [TODO_notes.txt](TODO_notes.txt) | Defectos conocidos, backlog y lo ya hecho | Antes de empezar una tarea y al terminarla |
| [arquitectura_eda_y_comandos.md](arquitectura_eda_y_comandos.md) | Guía detallada de eventos y comandos | Eventos, comandos, interfaces nuevas |
| [command_broker_proposal.md](command_broker_proposal.md) | **Histórico, no ejecutar** | — |

Fuera de esta carpeta: [`README.md`](../README.md) (presentación), [`docker/README.md`](../docker/README.md)
(entorno de pruebas) y [`docker/TODO_Dashboard.txt`](../docker/TODO_Dashboard.txt) (backlog del dashboard).
