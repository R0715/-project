#ifndef CAR_TELEMETRY_H
#define CAR_TELEMETRY_H

#include "control.h"

void Telemetry_Init(void);
void Telemetry_ReportStatus(ControlStatus status);
void Telemetry_Update(uint32_t now, const ControlStatus *status);

#endif
