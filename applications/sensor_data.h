#ifndef __SENSOR_DATA_H__
#define __SENSOR_DATA_H__

#include <rtthread.h>

// 传感器数据共享结构
typedef struct {
    float temp;
    float humi;
    rt_uint32_t co_vol;      // CO电压值（用于计算浓度）
    float lux;
    rt_bool_t temp_valid;
    rt_bool_t humi_valid;
    rt_bool_t co_valid;
    rt_bool_t lux_valid;
    rt_uint8_t fall;
} sensor_data_t;

// 蜂鸣器引脚定义
#define BUZZER_PIN               GET_PIN(B, 0)

extern sensor_data_t g_sensor;
extern rt_mutex_t sensor_lock;  // 改为指针类型

#endif /* __SENSOR_DATA_H__ */
