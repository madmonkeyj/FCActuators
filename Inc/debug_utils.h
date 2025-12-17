/**
  ******************************************************************************
  * @file    debug_utils.h
  * @brief   Debug utilities - redirects to debug_manager
  ******************************************************************************
  */

#ifndef DEBUG_UTILS_H_
#define DEBUG_UTILS_H_

/* All debug functions now provided by debug_manager */
#include "debug_manager.h"

/* Compatibility macro for old code */
#define DebugPrintSimple(str) DebugPrint("%s", str)

#endif /* DEBUG_UTILS_H_ */
