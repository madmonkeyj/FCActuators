/**
  ******************************************************************************
  * @file    debug_manager.h
  * @brief   Non-blocking debug output manager
  ******************************************************************************
  */

#ifndef DEBUG_MANAGER_H
#define DEBUG_MANAGER_H

#include "main.h"
#include <stdbool.h>
#include <stdarg.h>

/* Public functions */
bool DebugManager_Init(void);
void DebugManager_Update(void);
void DebugPrint(const char *format, ...);
void DebugPrintDirect(const char *str);  /* For critical errors only */

#endif /* DEBUG_MANAGER_H */
