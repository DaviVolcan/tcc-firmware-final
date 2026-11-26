

#ifndef SYSVIEW_H
#define SYSVIEW_H

#define SYSVIEW_MARKER_FOC 0

#ifndef SYSVIEW_TRACE_ADC_ISR
#define SYSVIEW_TRACE_ADC_ISR 0
#endif

#if defined(SYSVIEW_ENABLE) && SYSVIEW_ENABLE

#include "SEGGER_SYSVIEW.h"

#define SYSVIEW_ISR_ENTER()     SEGGER_SYSVIEW_RecordEnterISR()
#define SYSVIEW_ISR_EXIT()      SEGGER_SYSVIEW_RecordExitISR()
#define SYSVIEW_MARK_START(id)  SEGGER_SYSVIEW_MarkStart(id)
#define SYSVIEW_MARK_STOP(id)   SEGGER_SYSVIEW_MarkStop(id)

void SysView_Init(void);

#else

#define SYSVIEW_ISR_ENTER()     ((void)0)
#define SYSVIEW_ISR_EXIT()      ((void)0)
#define SYSVIEW_MARK_START(id)  ((void)0)
#define SYSVIEW_MARK_STOP(id)   ((void)0)
#define SysView_Init()          ((void)0)

#endif

#endif
