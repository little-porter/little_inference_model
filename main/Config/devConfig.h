#ifndef __DEVCONFIG_H__
#define __DEVCONFIG_H__
#include "sys.h"

typedef struct _devConfig{
    uint16_t modbusAddr;                        //modbus地址
    uint16_t batteryType;                       //电池类型
    float    capacity;                          //电池容量
    float    maxVoltage;                        //单体电池最大电压
    float    minVoltage;                        //单体电池最小电压
    uint16_t maxCycle;                          //最大循环次数    
    uint16_t commType;                          //通讯方式  
}devConfig_t;
extern devConfig_t devCfg;

void devConfig_init(void);

#endif
