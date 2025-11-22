#ifndef OCV_SOC_H
#define OCV_SOC_H

#include "sys.h"

float ocv_soc_get_from_discharge(float openVoltage,uint8_t type);
float ocv_soc_get_from_charge(float openVoltage,uint8_t type);


#endif
