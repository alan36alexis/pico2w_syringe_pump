#ifndef SYSTEM_DIAG_H
#define SYSTEM_DIAG_H

// Emite EV_SYS_HEAP_UPD cada SYSTEM_DIAG_PERIOD_MS: memoria, señal Wi-Fi y
// descartes MQTT. Llamar después de inicializar el CYW43.
void system_diag_start(void);

#endif // SYSTEM_DIAG_H
