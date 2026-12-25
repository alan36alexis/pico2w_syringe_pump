#pragma once
#include <stdbool.h>
/* Una cola se identifica por su dirección; el contenido lo maneja el que incluye core1_plant.h. */
typedef struct { int unused; } queue_t;
bool queue_try_add(queue_t *q, const void *data);
bool queue_try_remove(queue_t *q, void *data);
void queue_init(queue_t *q, unsigned element_size, unsigned element_count);
