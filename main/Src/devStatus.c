#include "devStatus.h"
#include "modbus.h"


#define DEVSTATUS_ALARM_STATUS_REG          0x200C
#define DEVSTATUS_FIRE_STATUS_REG           0x200E
#define DEVSTATUS_FAULT_STATUS_REG          0x5000
#define DEVSTATUS_RESULT_STATUS_REG         0x2000


#define DEVSTATUS_RSK_STATUS_REG            0x2008
#define DEVSTATUS_PREDRSK_STATUS_REG        0x2009


#define DEVSTATUS_STATUS_REG                0x100B

static uint16_t devResult[12] = {0};

static uint16_t devStatus = 0;

#define DEVSTATUS_RESULT_BIT                0
#define DEVSTATUS_FAULT_BIT                 1

typedef enum devStatus_io{
    DEVSTATUS_IO_PREALARM = 0,
    DEVSTATUS_IO_ALARM,
    DEVSTATUS_IO_EXECUTE,
}devStatus_io_t;




void devStatus_IO_config(void){
    gpio_num_t gpioBuf[4] = {GPIO_NUM_39,GPIO_NUM_40,GPIO_NUM_41,GPIO_NUM_42};

    for(int i = 0;i < 4;i++){
        gpio_config_t io_conf;
        io_conf.intr_type = GPIO_INTR_DISABLE;          // intr
        io_conf.mode = GPIO_MODE_OUTPUT;                // output
        io_conf.pin_bit_mask = (1ULL << gpioBuf[i]);   // GPIO
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;   // not pull down
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;       // not pull up
        gpio_config(&io_conf);
        gpio_set_level(gpioBuf[i],0);
    }
}

void devStatus_IO_status_set(devStatus_io_t ioType,uint8_t status){ 
    gpio_num_t gpioBuf[4] = {GPIO_NUM_39,GPIO_NUM_40,GPIO_NUM_41};

    if(status){
        gpio_set_level(gpioBuf[ioType],1);
    }else{
        gpio_set_level(gpioBuf[ioType],0);
    }

}

void devStatus_IO_handler(void){
    uint16_t rskStatus = 0,predRskStatus = 0;
    modbus_reg_read(DEVSTATUS_RSK_STATUS_REG,&rskStatus,1);
    modbus_reg_read(DEVSTATUS_PREDRSK_STATUS_REG,&predRskStatus,1);

    if(rskStatus >= 80*100){
        devStatus_IO_status_set(DEVSTATUS_IO_ALARM,1);
        devStatus_IO_status_set(DEVSTATUS_IO_EXECUTE,1);
    }else{
        devStatus_IO_status_set(DEVSTATUS_IO_ALARM,0);
        devStatus_IO_status_set(DEVSTATUS_IO_EXECUTE,0);
    }

    if(predRskStatus >= 80*100){
        devStatus_IO_status_set(DEVSTATUS_IO_PREALARM,1);
    }else{
        devStatus_IO_status_set(DEVSTATUS_IO_PREALARM,0);
    }
}

void devStatus_update_handler(void){
    uint16_t alarmStatus = 0, fireStatus = 0, faultStatus[6] = {0};
    uint16_t result[12] = {0};
    modbus_reg_read(DEVSTATUS_ALARM_STATUS_REG,&alarmStatus,1);
    modbus_reg_read(DEVSTATUS_FIRE_STATUS_REG,&fireStatus,1);
    modbus_reg_read(DEVSTATUS_FAULT_STATUS_REG,faultStatus,6);
    modbus_reg_read(DEVSTATUS_RESULT_STATUS_REG,result,12);
    if(alarmStatus != 0 || fireStatus != 0 || memcmp(devResult,result,12*2) != 0){
        devStatus |= (1 << DEVSTATUS_RESULT_BIT);
        memcpy(devResult,result,12*2);
    }else{
        devStatus &= ~(1 << DEVSTATUS_RESULT_BIT);
    }

    for(int i = 0;i < 6;i++){
        if(faultStatus[i] != 0){
            devStatus |= (1 << DEVSTATUS_FAULT_BIT);
            break;
        }else{
            devStatus &= ~(1 << DEVSTATUS_FAULT_BIT);
        }
    }

    modbus_reg_write(DEVSTATUS_STATUS_REG,&devStatus,1);
}

void devStatus_task_handler(void *pvParameters){
    while(1){
        devStatus_update_handler();
        devStatus_IO_handler();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}




void devStatus_init(void){
    devStatus = 0;
    modbus_reg_write(DEVSTATUS_STATUS_REG,&devStatus,1);
    modbus_reg_read(DEVSTATUS_RESULT_STATUS_REG,devResult,12);
    devStatus_IO_config();
    xTaskCreatePinnedToCore(devStatus_task_handler,"devStatusTask",1024*5,NULL,6,NULL,0);
}


