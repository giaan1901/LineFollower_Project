#ifndef BSP_LOADCELL_H
#define BSP_LOADCELL_H

#include <stdbool.h>
#include <stdint.h>

void BSP_LoadCell_Init(void);
/* Return immediately if the HX711 has no ready conversion. */
bool BSP_LoadCell_TryRead(int32_t *raw);

#endif
