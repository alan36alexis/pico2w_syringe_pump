# Instrucciones para agentes de programación y asistentes LLM

**Antes de analizar, proponer o modificar cualquier cosa, leé la carpeta [`ai_comm/`](ai_comm/).**
Sus lineamientos son obligatorios.

## Orden de lectura

1. [`ai_comm/README.md`](ai_comm/README.md) — índice: qué documento cubre cada área.
2. [`ai_comm/CLAUDE_CODE_CONTEXT.md`](ai_comm/CLAUDE_CODE_CONTEXT.md) — arquitectura y **reglas invariantes (sección 9)**. Leer completo. Vale para cualquier asistente, no solo Claude.
3. El contrato del área que vayas a tocar, según el índice.

## Reglas

- Un cambio que viole una regla invariante es incorrecto aunque compile. Si el pedido del usuario la contradice, avisale antes de hacerlo.
- Si un cambio altera un contrato (tópicos, layout de flash, tabla FSM, DTOs, pines), actualizá el documento en el mismo cambio.
- Si el código y un documento no coinciden, el código describe el comportamiento actual: reportá la diferencia y corregí el documento.
- No hagas commits, pushes ni cambios de rama sin un pedido explícito.
