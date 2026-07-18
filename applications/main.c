#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <wlan_mgnt.h>
#include <wlan_cfg.h>
#include <wlan_prot.h>
#include "paho_mqtt.h"
#include "pca9685.h"
#include <aht10.h>
#include "sensor_lsc_ap3216c.h"
#include "spi_ble_rw007.h"
#include "ui/ui.h"
#include <drivers/serial.h>

#define DBG_TAG "main"
#define DBG_LVL         DBG_LOG
#include <rtdbg.h>

//定义线程
rt_thread_t thread_mqtt, thread_co, thread_ap3216c, thread_aht21, thread_pca,thread_lvgl_my,thread_k210;

//定义事件
rt_event_t event_pca;
rt_event_t event_k210 = RT_NULL;
//事件标志
#define event_duoji1_on    (1 << 0)   // 0x01
#define event_duoji1_off   (1 << 1)   // 0x02
// 定义 K210 线程关注的事件标志
#define K210_EVENT_KEY_PRESSED  (1 << 2)  // 按键按下事件
#define K210_EVENT_UART_RX      (1 << 3)  // 串口收到数据事件
//#define event_co_ready     (1 << 2)   // 0x04  CO数据就绪
//#define event_aht_ready    (1 << 3)   // 0x08  温湿度数据就绪
//#define event_ap3216_ready (1 << 4)   // 0x10  光照数据就绪
//#define event_pub_request  (1 << 5)   // 0x20  请求立即发布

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
    rt_uint8_t bmp;
    rt_uint8_t sq;
    rt_uint8_t where;
    rt_uint8_t face_e;
    rt_uint8_t face_s;
} sensor_data_t;

static sensor_data_t g_sensor = {0};  // 全局传感器数据
static struct rt_mutex sensor_lock;    // 保护共享数据的互斥锁

//WiFi配置
#define WIFI_SSID     "king"
#define WIFI_PASSWORD "12345678"

//mqtt配置
#define MQTT_TEST_SERVER_URI    "tcp://33.tcp.cpolar.top:13233"
#define MQTT_CLIENTID           "rtthread-mqtt"
#define MQTT_USERNAME           "Ty"
#define MQTT_PASSWORD           "123"
#define MQTT_SUBTOPIC           "test"    //订阅主题
#define MQTT_SUBTOPIC2          "test2"    //订阅主题
#define MQTT_PUBTOPIC           "test"    //发布主题
#define MQTT_PUBTOPIC2          "test2"
#define MQTT_WILLMSG            "Goodbye!"      //客户端异常断开时服务器发送的消息
#define MQTT_TEST_QOS           0
#define MQTT_PUB_SUB_BUF_SIZE   256

static MQTTClient client;
static rt_uint32_t pub_count = 0, sub_count = 0; //发布消息次数 ，接收消息次数
static int recon_count = 0;                     //重连次数

static int wifi_flag = 0;
static int mqtt_flag = 0;

//PCA配置
#define I2C_BUS_NAME    "i2c1"
#define PCA9685_ADDR    0x40
static pca9685_device_t g_dev = RT_NULL;

//AHT21配置
#define AHT_I2C_BUS_NAME "i2c3"

//ap3216配置
ap3216c_device_t dev;
const char *i2c_bus_name = "i2c2";
int count = 0;

//Co传感器配置
#define ADC_DEV_NAME        "adc1"  /* ADC 设备名称 */
#define ADC_DEV_CHANNEL     0       /* ADC 通道 */
rt_adc_device_t adc_dev;            /* ADC 设备句柄 */

#define REFER_VOLTAGE       330         /* 参考电压 3.3V,数据精度乘以100保留2位小数*/
#define CONVERT_BITS        (1 << 12)   /* 转换位数为12位 */

//k210传输
#define to_k210            "uart2"
#define k210_BAUD          115200

/* 配置 LED 灯引脚 */
//#define PIN_LED_B              GET_PIN(F, 11)      // PF11 :  LED_B        --> LED
//#define PIN_LED_R              GET_PIN(F, 12)      // PF12 :  LED_R        --> LED

//按键引脚
#define KEY_PIN                  GET_PIN(C, 4)   //下一页
#define KEY_PIN_2                GET_PIN(C, 0)
#define KEY_PIN_3                GET_PIN(C, 1)   //上一页
#define KEY_PIN_K210             GET_PIN(C, 5)

#define BUZZER_PIN               GET_PIN(B, 4)
#define MOTER_PIN                GET_PIN(E, 11)

static int key_pressed = 0;  // 0=空闲, 1=已按下
static int key_pressed_2 = 0;
static int key_pressed_3 = 0;

static void mq_start(void);

//信号量：用于等待 WiFi 连接就绪
static struct rt_semaphore net_ready_sem;

// WiFi 事件回调
static void wlan_ready_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    LOG_I("WiFi Ready! Network is connected and IP assigned.");
    wifi_flag = 1;

    /* 关键改动：只有网络真正就绪后，才允许初始化并启动 MQTT 客户端 */
    mq_start();
}

static void wlan_disconnect_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    LOG_W("WiFi disconnected!");
}


static void wlan_connect_fail_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    LOG_E("WiFi connect failed!");
}

// WiFi 连接函数
static int wifi_auto_connect(void)
{
    struct rt_wlan_info info;

    /* 注册 WiFi 事件回调 */
    rt_wlan_register_event_handler(RT_WLAN_EVT_READY, wlan_ready_handler, RT_NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_STA_DISCONNECTED, wlan_disconnect_handler, RT_NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_STA_CONNECTED_FAIL, wlan_connect_fail_handler, RT_NULL);

    /* 设置 WiFi 模式为 STA */
    rt_wlan_set_mode(RT_WLAN_DEVICE_STA_NAME, RT_WLAN_STATION);

    /* 填充 WiFi 信息 */
    rt_memset(&info, 0, sizeof(info));
    info.security = SECURITY_WPA2_AES_PSK;
    info.band = RT_802_11_BAND_2_4GHZ;     // RW007 仅支持 2.4G
    rt_strncpy((char *)info.ssid.val, WIFI_SSID, sizeof(info.ssid.val) - 1);
    info.ssid.len = rt_strlen(WIFI_SSID);

    LOG_I("Connecting to WiFi: %s ...", WIFI_SSID);

    /* 执行连接（非阻塞） */
    rt_err_t result = rt_wlan_connect_adv(&info, WIFI_PASSWORD);
    if (result != RT_EOK)
    {
        LOG_E("WiFi connect start failed within WLAN framework!");
        wifi_flag = 0;
        return -RT_ERROR;
    }

    return RT_EOK;
}

/* 从机 MAC 地址 */
static rt_uint8_t slave_addr[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};

static rt_bool_t  g_connected    = RT_FALSE;
static rt_uint16_t g_conn_handle = 0xFFFF;
static rt_uint32_t g_heartbeat   = 0;


static void ble_notify_cb(rt_uint16_t ntf_type, void *data, rt_uint16_t len)
{
    switch (ntf_type) {
    case RW007_BLE_NTF_TYPE_CONNECT: {
        struct rw007_ble_gap_event_connect *evt = data;
        g_conn_handle = evt->conn_handle;
        g_connected   = RT_TRUE;
        LOG_I("[SLAVE] Connected, handle=%d", g_conn_handle);
        break;
    }
    case RW007_BLE_NTF_TYPE_DISCONN:
        g_conn_handle = 0xFFFF;
        g_connected   = RT_FALSE;
        LOG_W("[SLAVE] Disconnected");
        break;
    default:
        break;
    }
}

/* ==================== 心跳线程（供主机检测信号强度） ==================== */

static void heartbeat_thread(void *parameter)
{
    while (1) {
        if (g_connected && g_conn_handle != 0xFFFF) {
            rt_uint8_t hb[8];
            hb[0] = 0xAA;                       // 帧头
            hb[1] = 0x55;
            hb[2] = slave_addr[5];              // 设备ID
            hb[3] = slave_addr[4];
            hb[4] = (g_heartbeat >> 24) & 0xFF; // 计数器（主机可据此判丢包）
            hb[5] = (g_heartbeat >> 16) & 0xFF;
            hb[6] = (g_heartbeat >>  8) & 0xFF;
            hb[7] =  g_heartbeat        & 0xFF;

            rw007_ble_uuid_t uuid = {
                .type = BLE_UUID_TYPE_16,
                .uuid.uuid16 = 0xFF01
            };
            rw007_ble_gattc_write_by_uuid(g_conn_handle, &uuid, hb, 8);

            LOG_I("[SLAVE] Heartbeat #%d sent", g_heartbeat);
            g_heartbeat++;
        }
        rt_thread_mdelay(1000);  // 固定1秒间隔，方便主机算丢包/抖动
    }
}


/*一些回调函数*/
//订阅消息的回调函数
static void mqtt_sub_callback(MQTTClient *c, MessageData *msg_data)
{
    sub_count ++;
    //获得主题名
    rt_uint8_t BMP, SQ, WHERE;
    char *topic = rt_malloc(msg_data->topicName->lenstring.len +1);
    if(topic)
    {
        rt_memcpy(topic, msg_data->topicName->lenstring.data, msg_data->topicName->lenstring.len);
        topic[msg_data->topicName->lenstring.len] = '\0';
    }

    //获得消息内容
    char *payload = rt_malloc(msg_data->message->payloadlen +1);
    if(payload)
    {
        rt_memcpy(payload, msg_data->message->payload, msg_data->message->payloadlen);
        payload[msg_data->message->payloadlen] = '\0';
    }

    // 打印接收到的消息
    LOG_I("Message received!");
    LOG_I("   Topic   : %s", topic ? topic : "(unknown)");
    LOG_I("   Payload : %s", payload ? payload : "(empty)");
    LOG_I("   Total received: %d", sub_count);



    if(topic && payload && strcmp(topic, MQTT_SUBTOPIC) == 0)
    {
        int temp_bmp = -1, temp_sq = -1, temp_where = -1;
        char *ptr;

        // 分别查找关键字
        if ((ptr = strstr((char *)payload, "\"BMP\":")) != NULL) {
            sscanf(ptr, "\"BMP\":%d", &temp_bmp);
        }
        if ((ptr = strstr((char *)payload, "\"SQ\":")) != NULL) {
            sscanf(ptr, "\"SQ\":%d", &temp_sq);
        }
        if ((ptr = strstr((char *)payload, "\"WHERE\":")) != NULL) {
            sscanf(ptr, "\"WHERE\":%d", &temp_where);
        }
        if (temp_bmp != -1 || temp_sq != -1 || temp_where != -1)
        {
            rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);

            if (temp_bmp != -1)   g_sensor.bmp   = (rt_uint8_t)temp_bmp;
            if (temp_sq != -1)   g_sensor.sq    = (rt_uint8_t)temp_sq;
            if (temp_where != -1) g_sensor.where = (rt_uint8_t)temp_where;

            rt_mutex_release(&sensor_lock);
        }
    }
    // 释放临时内存
    if (topic) rt_free(topic);
    if (payload) rt_free(payload);

}


// 发送字符串
static void mqtt_pub_string(const char *topic, const char *payload)
{
    MQTTMessage msg = {
        .qos = MQTT_TEST_QOS,
        .retained = 0,
        .payload = (void *)payload,
        .payloadlen = rt_strlen(payload)
    };

    MQTTPublish(&client, topic, &msg);
}

//连接成功时的回调，当前为空。
static void mqtt_connect_callback(MQTTClient *c)
{
    mqtt_flag = 1;
    return;
}

//重连计数
static void mqtt_online_callback(MQTTClient *c)
{
    mqtt_flag = 1;
    recon_count ++;
    return;
}

//离线时的回调，这里为空
static void mqtt_offline_callback(MQTTClient *c)
{
    return;
}

//初始化mqtt客户端并启动
static void mq_start(void)
{
    /* init condata param by using MQTTPacket_connectData_initializer */
    MQTTPacket_connectData condata = MQTTPacket_connectData_initializer;

    rt_memset(&client, 0, sizeof(MQTTClient));

    LOG_I("MQTT client init started");

    /* config MQTT context param */
    {
        client.uri = MQTT_TEST_SERVER_URI;

        /* config connect param */
        rt_memcpy(&client.condata, &condata, sizeof(condata));
        client.condata.clientID.cstring = MQTT_CLIENTID;
        client.condata.keepAliveInterval = 60;
        client.condata.cleansession = 1;
        client.condata.username.cstring = MQTT_USERNAME;
        client.condata.password.cstring = MQTT_PASSWORD;

        /* config MQTT will param. */
        client.condata.willFlag = 1;
        client.condata.will.qos = MQTT_TEST_QOS;
        client.condata.will.retained = 0;
        client.condata.will.topicName.cstring = MQTT_PUBTOPIC;
        client.condata.will.message.cstring = MQTT_WILLMSG;

        /* rt_malloc buffer. */
        client.buf_size = client.readbuf_size = MQTT_PUB_SUB_BUF_SIZE;
        LOG_I("Allocating MQTT buffers (%d bytes each)", client.buf_size);

        client.buf = rt_malloc(client.buf_size);
        if (client.buf == RT_NULL) {
            LOG_E("Failed to allocate MQTT write buffer!");
            goto _exit;
        }

        client.readbuf = rt_malloc(client.readbuf_size);
        if (client.readbuf == RT_NULL) {
            LOG_E("Failed to allocate MQTT read buffer!");
            goto _exit;
        }

        LOG_I("MQTT buffers allocated successfully");

        /* set event callback function */
        client.connect_callback = mqtt_connect_callback;
        client.online_callback = mqtt_online_callback;
        client.offline_callback = mqtt_offline_callback;

        /* set subscribe table and event callback */
        client.messageHandlers[0].topicFilter = rt_strdup(MQTT_SUBTOPIC);
        if (client.messageHandlers[0].topicFilter == RT_NULL) {
            LOG_E("Failed to allocate topic filter!");
            goto _exit;
        }
        client.messageHandlers[0].callback = mqtt_sub_callback;
        client.messageHandlers[0].qos = MQTT_TEST_QOS;

        /* set default subscribe event callback */
        client.defaultMessageHandler = mqtt_sub_callback;
    }

    /* run mqtt client */
    LOG_I("Starting MQTT client thread...");
    int ret = paho_mqtt_start(&client);
    if (ret != PAHO_SUCCESS) {
        LOG_E("paho_mqtt_start failed with error: %d", ret);
        goto _exit;
    }
    LOG_I("MQTT client thread started successfully");

    return;

_exit:
    LOG_E("MQTT client init failed, cleaning up...");
    if (client.buf)
    {
        rt_free(client.buf);
        client.buf = RT_NULL;
    }
    if (client.readbuf)
    {
        rt_free(client.readbuf);
        client.readbuf = RT_NULL;
    }
    if (client.messageHandlers[0].topicFilter) {
        rt_free(client.messageHandlers[0].topicFilter);
        client.messageHandlers[0].topicFilter = RT_NULL;
    }
    return;
}

static void anim_set_opa(void *obj, int32_t v)
{
    lv_obj_set_style_opa(obj, v, 0);
}

static void scr_load_fade(lv_obj_t *new_scr)
{
    lv_obj_set_style_opa(new_scr, LV_OPA_TRANSP, 0);

    lv_scr_load(new_scr);

    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, new_scr);
    lv_anim_set_values(&a, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_exec_cb(&a, anim_set_opa);
    lv_anim_set_time(&a, 250);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_start(&a);
}

/* 底层 I2C 写，确保数据到达 */
static rt_err_t servo_write_raw(pca9685_device_t dev, rt_uint8_t ch, rt_uint16_t on, rt_uint16_t off)
{
#ifdef RT_USING_I2C
    struct rt_i2c_msg msgs;
    rt_uint8_t buf[5];
    rt_uint8_t reg_base = 0x06 + 4 * ch;

    buf[0] = reg_base;
    buf[1] = on & 0xFF;
    buf[2] = (on >> 8) & 0x0F;
    buf[3] = off & 0xFF;
    buf[4] = (off >> 8) & 0x0F;

    msgs.addr  = dev->i2c_addr;
    msgs.flags = RT_I2C_WR;
    msgs.buf   = buf;
    msgs.len   = 5;

    if (rt_i2c_transfer((struct rt_i2c_bus_device *)dev->bus, &msgs, 1) == 1)
        return RT_EOK;
#endif
    return -RT_ERROR;
}

#define SERVO_MIN       102
#define SERVO_MID       307
#define SERVO_MAX       512

static void servo_readback(pca9685_device_t dev, rt_uint8_t ch)
{
    rt_uint8_t base = 0x06 + 4 * ch;
    rt_uint8_t on_l, on_h, off_l, off_h;
    pca9685_read_reg(dev, base + 0, &on_l);
    pca9685_read_reg(dev, base + 1, &on_h);
    pca9685_read_reg(dev, base + 2, &off_l);
    pca9685_read_reg(dev, base + 3, &off_h);
    rt_uint16_t off = off_l | ((off_h & 0x0F) << 8);
    LOG_I("CH%d READBACK: OFF=%d [0x%02X]=0x%02X [0x%02X]=0x%02X [0x%02X]=0x%02X [0x%02X]=0x%02X",
          ch, off, base, on_l, base+1, on_h, base+2, off_l, base+3, off_h);
}

static void servo_set_angle(pca9685_device_t dev, rt_uint8_t ch, rt_uint8_t angle)
{
    rt_uint16_t off;
    if (angle > 180) angle = 180;
    off = SERVO_MIN + (rt_uint16_t)angle * (SERVO_MAX - SERVO_MIN) / 180;
    servo_write_raw(dev, ch, 0, off);

}

//各个线程
void thread_pca_entry(void *p)
{
    pca9685_device_t dev = RT_NULL;
    rt_uint8_t reg_val;
    rt_uint32_t recved_event;
    int i;

    dev = pca9685_init(I2C_BUS_NAME, PCA9685_ADDR);
    if (dev == RT_NULL) {
        LOG_E("init failed!");
        return;
    }
    g_dev = dev;

    pca9685_read_reg(dev, PCA9685_MODE1, &reg_val);
    LOG_I("MODE1 = 0x%02X", reg_val);
    pca9685_read_reg(dev, PCA9685_MODE2, &reg_val);
    LOG_I("MODE2 = 0x%02X", reg_val);

    for (i = 0; i < 20; i++) {
        if (i % 2) {
            servo_set_angle(dev, 0, 0);   // 0号舵机到 0 度
            servo_set_angle(dev, 1, 180); // 1号舵机到 180 度
        } else {
            servo_set_angle(dev, 0, 180); // 0号舵机到 180 度
            servo_set_angle(dev, 1, 0);   // 1号舵机到 0 度
        }
        rt_thread_mdelay(200); // 每次摆动后等待 200ms
    }

    while(1)
    {

        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        rt_uint32_t c = g_sensor.co_vol;
        rt_mutex_release(&sensor_lock);

        int c_vol = (int)c;

        rt_event_recv(event_pca, event_duoji1_on | event_duoji1_off,
                      RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                      RT_WAITING_FOREVER, &recved_event);

        if (recved_event & event_duoji1_on)
            servo_set_angle(dev, 0, 90);
        else if (recved_event & event_duoji1_off)
            servo_set_angle(dev, 0, 0);

        if((c_vol /1000) >= 2 )
            servo_set_angle(dev, 1, 90);
        else
            servo_set_angle(dev, 1, 0);

    }
}

void thread_aht21_entry(void *parameter)
{
    aht10_device_t AHT = aht10_init(AHT_I2C_BUS_NAME);
    float Temp, Humi;

    while(1) {
        Humi = aht10_read_humidity(AHT);
        Temp = aht10_read_temperature(AHT);

        if((int)Temp >= 26)
        {
            rt_pin_write(MOTER_PIN, PIN_HIGH);
            LOG_D("MOTER!!!");
        }
        else
            rt_pin_write(MOTER_PIN, PIN_LOW);

        // 更新共享数据
        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        g_sensor.temp = Temp;
        g_sensor.humi = Humi;
        g_sensor.temp_valid = RT_TRUE;
        g_sensor.humi_valid = RT_TRUE;
        rt_mutex_release(&sensor_lock);

        // 发送事件
        //rt_event_send(event_pca, event_aht_ready);

//        rt_kprintf("TEM: %d.%d\n", (int)Temp, (int)(Temp*10)%10);
//        rt_kprintf("HUMI: %d.%d %%\n", (int)Humi, (int)(Humi*10)%10);
        rt_thread_mdelay(2000);
    }
}

void thread_ap3216c_entry(void *parameter)
{
    dev = ap3216c_init(i2c_bus_name);
    float brightness;

    while (1) {
        brightness = ap3216c_read_ambient_light(dev);

        // 更新共享数据
        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        g_sensor.lux = brightness;
        g_sensor.lux_valid = RT_TRUE;
        rt_mutex_release(&sensor_lock);

        // 发送事件
        //rt_event_send(event_pca, event_ap3216_ready);

        //LOG_D("LUX: %d.%d(lux).", (int)brightness, ((int)(10 * brightness) % 10));
        rt_thread_mdelay(1500);
    }
}

void thread_co_entry(void *parameter)
{
    rt_adc_device_t adc_dev;
    rt_uint32_t value, vol;
    rt_err_t ret = RT_EOK;

    adc_dev = (rt_adc_device_t)rt_device_find(ADC_DEV_NAME);
    if (adc_dev == RT_NULL) return;
    ret = rt_adc_enable(adc_dev, ADC_DEV_CHANNEL);

    while(1) {
        value = rt_adc_read(adc_dev, ADC_DEV_CHANNEL);
        vol = value * REFER_VOLTAGE / CONVERT_BITS;

        // 更新共享数据（加锁保护）
        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        g_sensor.co_vol = vol;
        g_sensor.co_valid = RT_TRUE;
        rt_mutex_release(&sensor_lock);

        // 发送事件通知 MQTT 线程
        //rt_event_send(event_pca, event_co_ready);

        //rt_kprintf("CO :%d.%02d \n", vol / 1000, (vol % 1000)/10);
        rt_thread_mdelay(1000);
    }
}

void thread_mqtt_entry(void *p)
{
    while(1) {
        rt_thread_mdelay(5000);  // 每5秒发布一次

        if (!client.isconnected) continue;

        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        float t = g_sensor.temp, h = g_sensor.humi, l = g_sensor.lux;
        rt_uint32_t c = g_sensor.co_vol;
        rt_uint8_t e = g_sensor.face_e, s = g_sensor.face_s;
        rt_mutex_release(&sensor_lock);

        char buf[256];
        char buf_2[128];
        // 使用整数格式化，避免浮点数格式不支持问题
        int temp_int = (int)(t * 10);
        int humi_int = (int)(h * 10);
        int co_int = (int)c;  // co_vol 单位是毫伏
        int lux_int = (int)(l * 10);
        int e_int = (int)e;
        int s_int = (int)s;

        rt_snprintf(buf, sizeof(buf),
            "{\"temp\":%d.%d,\"humi\":%d.%d,\"co\":%d.%03d,\"lux\":%d.%d}",
            temp_int / 10, temp_int % 10,
            humi_int / 10, humi_int % 10,
            co_int / 1000, co_int % 1000,
            lux_int / 10, lux_int % 10);
        mqtt_pub_string(MQTT_PUBTOPIC, buf);

        rt_snprintf(buf_2, sizeof(buf_2), "{\"name\":\"%s\"}", s_int ? "主人" : "UNKNOWN");

        if(s_int |e_int)
            mqtt_pub_string(MQTT_PUBTOPIC2, buf_2);

        rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
        g_sensor.face_s = 0;
        g_sensor.face_e = 0;
        rt_mutex_release(&sensor_lock);

    }
}

void thread_lvgl__my_entry(void *p)
{
    rt_thread_mdelay(100);

    if (ui_Screen3 != NULL)
   {
       lv_scr_load(ui_Screen3);
   }


    while(1) {

        lv_task_handler();

        if (key_pressed == 0 && rt_pin_read(KEY_PIN) == PIN_LOW)
        {
            rt_thread_mdelay(20);  // 消抖

            if (rt_pin_read(KEY_PIN) == PIN_LOW)
            {
                key_pressed = 1;
                LOG_I("Key pressed!");

                /* 模拟 Button3 按下效果 */
                if (ui_Button3 != NULL)
                {
                    lv_event_send(ui_Button3, LV_EVENT_PRESSED, NULL);
                    rt_thread_mdelay(150);  // 视觉反馈，这里可以阻塞，因为只执行一次
                    lv_event_send(ui_Button3, LV_EVENT_RELEASED, NULL);
                    lv_event_send(ui_Button3, LV_EVENT_CLICKED, NULL);
                }

                /* 带动画切屏 */
                if (ui_Screen2 != NULL)
                {
                    LOG_I("Animating to Screen2...");
                    scr_load_fade(ui_Screen2);
                }
                else
                {
                    LOG_E("ui_Screen2 is NULL!");
                }
            }
        }
        else if (key_pressed == 1 && rt_pin_read(KEY_PIN) == PIN_HIGH)
        {
            rt_thread_mdelay(20);
            if (rt_pin_read(KEY_PIN) == PIN_HIGH)
                key_pressed = 0;
        }

        if (key_pressed_2 == 0 && rt_pin_read(KEY_PIN_2) == PIN_LOW)
        {
            rt_thread_mdelay(20);  // 消抖

            if (rt_pin_read(KEY_PIN_2) == PIN_LOW)
            {
                key_pressed_2 = 1;
                LOG_I("Key_2 pressed!");

                lv_obj_add_flag(ui_Image1, LV_OBJ_FLAG_HIDDEN);
                rt_thread_mdelay(1000);
                lv_obj_clear_flag(ui_Image1, LV_OBJ_FLAG_HIDDEN);
            }
        }
        else if (key_pressed_2 == 1 && rt_pin_read(KEY_PIN_2) == PIN_HIGH)
        {
            rt_thread_mdelay(20);
            if (rt_pin_read(KEY_PIN_2) == PIN_HIGH)
                key_pressed_2 = 0;
        }

        if (key_pressed_3 == 0 && rt_pin_read(KEY_PIN_3) == PIN_LOW)
        {
            rt_thread_mdelay(20);  // 消抖

            if (rt_pin_read(KEY_PIN_3) == PIN_LOW)
            {
                key_pressed_3 = 1;
                LOG_I("Key pressed!");

                if (ui_Button6 != NULL)
                {
                    lv_event_send(ui_Button6, LV_EVENT_PRESSED, NULL);
                    rt_thread_mdelay(150);  // 视觉反馈，这里可以阻塞，因为只执行一次
                    lv_event_send(ui_Button6, LV_EVENT_RELEASED, NULL);
                    lv_event_send(ui_Button6, LV_EVENT_CLICKED, NULL);
                }

                /* 带动画切屏 */
                if (ui_Screen3 != NULL)
                {
                    LOG_I("Animating to Screen3...");
                    scr_load_fade(ui_Screen3);
                }
                else
                {
                    LOG_E("ui_Screen2 is NULL!");
                }
            }
        }
        else if (key_pressed_3 == 1 && rt_pin_read(KEY_PIN_3) == PIN_HIGH)
        {
            rt_thread_mdelay(20);
            if (rt_pin_read(KEY_PIN_3) == PIN_HIGH)
                key_pressed_3 = 0;
        }








        if (lv_scr_act() == ui_Screen3)
        {
           rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
           float t = g_sensor.temp, h = g_sensor.humi, l = g_sensor.lux;
           rt_uint32_t c = g_sensor.co_vol;
           rt_mutex_release(&sensor_lock);

           int temp_int = (int)(t * 10);
           int humi_int = (int)(h * 10);
           int co_int = (int)c;  // co_vol 单位是毫伏
           int lux_int = (int)(l * 10);


           lv_label_set_text_fmt(ui_Label2, "%d.%d% ", co_int/10, co_int % 10);
           lv_label_set_text_fmt(ui_Label1, "%d.%d", temp_int / 10, temp_int % 10);
           lv_label_set_text_fmt(ui_Label3, "%d.%d%%", humi_int / 10, humi_int % 10);
           lv_label_set_text_fmt(ui_Label5, "%dlux", lux_int / 10);

           if(wifi_flag)
              lv_obj_add_flag(ui_Image1, LV_OBJ_FLAG_HIDDEN);
           else
               lv_obj_add_flag(ui_Image1, LV_OBJ_FLAG_HIDDEN);
           if(mqtt_flag)
              lv_obj_clear_flag(ui_Label11, LV_OBJ_FLAG_HIDDEN);
           else
              lv_obj_add_flag(ui_Label11, LV_OBJ_FLAG_HIDDEN);

           rt_thread_mdelay(5);
        }

        //心率：ui_Label15，血氧:ui_Label17,位置：ui_Label12
        else if (lv_scr_act() == ui_Screen2)
        {
            rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
            rt_uint8_t b = g_sensor.bmp, s = g_sensor.sq, w = g_sensor.where;
            rt_mutex_release(&sensor_lock);

            lv_label_set_text_fmt(ui_Label15, "%d ", b);
            lv_label_set_text_fmt(ui_Label17, "%d% ", s);
            switch(w)
            {
                case 0: lv_label_set_text_fmt(ui_Label12, "出门"); break;
                case 1: lv_label_set_text_fmt(ui_Label12, "客厅"); break;
                case 2: lv_label_set_text_fmt(ui_Label12, "厨房"); break;
                case 3: lv_label_set_text_fmt(ui_Label12, "厕所"); break;
                case 4: lv_label_set_text_fmt(ui_Label12, "卧室"); break;
                default:lv_label_set_text_fmt(ui_Label12, "出门"); break;
            }

        }


        rt_thread_mdelay(20);

    }
}

static struct rt_semaphore k210_rx_sem; /* 串口接收同步信号量 */
static rt_device_t uart_dev = RT_NULL;


/* 串口接收回调：只触发串口事件 */
static rt_err_t uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    if (event_k210 != RT_NULL)
    {
        rt_event_send(event_k210, K210_EVENT_UART_RX);
    }
    return RT_EOK;
}

/* 按键中断回调：只触发按键事件，绝不在中断里写串口，安全且迅速 */
static void k210_key_irq_handler(void *args)
{
    if (event_k210 != RT_NULL)
    {
        rt_event_send(event_k210, K210_EVENT_KEY_PRESSED);
    }
}

void thread_k210_entry(void *p)
{
    static char rx_buffer[32];
    static int rx_index = 0;
    char ch;
    rt_uint32_t recved_event;
    rt_uint8_t temp_face_s = 0;
    rt_uint8_t temp_face_e = 0;

    /* 1. 创建 K210 专用的事件集 */
    event_k210 = rt_event_create("ev_k210", RT_IPC_FLAG_FIFO);
    if (event_k210 == RT_NULL) {
        LOG_E("Create K210 event failed!");
        return;
    }

    /* 2. 打开 UART 设备并挂载回调 */
    uart_dev = rt_device_find(to_k210);
    if (uart_dev == RT_NULL) {
        LOG_E("Cannot find UART device: %s", to_k210);
        return;
    }
    rt_device_open(uart_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
    rt_device_set_rx_indicate(uart_dev, uart_rx_ind);

    /* 3. 配置按键中断 */
    rt_pin_mode(KEY_PIN_K210, PIN_MODE_INPUT_PULLUP);
    rt_pin_attach_irq(KEY_PIN_K210, PIN_IRQ_MODE_FALLING, k210_key_irq_handler, RT_NULL);
    rt_pin_irq_enable(KEY_PIN_K210, PIN_IRQ_ENABLE);

    LOG_I("K210 Thread & Key IRQ fully initialized.");

    while (1)
    {
        /* 4. 同时等待 按键事件 OR 串口接收事件 (任何一个发生都会唤醒线程) */
        if (rt_event_recv(event_k210, K210_EVENT_KEY_PRESSED | K210_EVENT_UART_RX,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          RT_WAITING_FOREVER, &recved_event) == RT_EOK)
        {
            /* ---------------- 模块一：处理按键发送逻辑 ---------------- */
            if (recved_event & K210_EVENT_KEY_PRESSED)
            {
                // 此时在线程上下文中执行写操作，100% 安全
                if (uart_dev != RT_NULL)
                {
                    rt_device_write(uart_dev, 0, "t", 1);
                    LOG_I("Key triggered: 't' sent to K210.");
                }
            }

            /* ---------------- 模块二：处理串口接收逻辑 ---------------- */
            if (recved_event & K210_EVENT_UART_RX)
            {
                // 循环读取所有数据字节
                while (rt_device_read(uart_dev, 0, &ch, 1) == 1)
                {
                    if (ch == '\n' || ch == '\r')
                    {
                        if (rx_index > 0)
                        {
                            rx_buffer[rx_index] = '\0'; // 字符串截断

                            if (strcmp(rx_buffer, "on") == 0) {
                                rt_event_send(event_pca, event_duoji1_on);
                                LOG_I("Action: ON");
                                temp_face_s = 1;
                                rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
                                g_sensor.face_s = (rt_uint8_t)temp_face_s;
                                rt_mutex_release(&sensor_lock);
                            }
                            else if (strcmp(rx_buffer, "off") == 0) {
                                rt_event_send(event_pca, event_duoji1_off);
                                LOG_I("Action: OFF");
                                temp_face_e = 1;
                                rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
                                g_sensor.face_e = (rt_uint8_t)temp_face_e;
                                rt_mutex_release(&sensor_lock);
                            }
                            rx_index = 0; // 清空索引
                        }
                        temp_face_s = 0;
                        temp_face_e = 0;
                    }
                    else
                    {
                        if (rx_index < sizeof(rx_buffer) - 1)
                        {
                            rx_buffer[rx_index++] = ch;
                        }
                        else
                        {
                            rx_index = 0; // 溢出保护
                        }
                    }
                }
            }
        }
    }
}

int main(void)
{
    /* 初始化硬件引脚 */
    rt_pin_mode(KEY_PIN, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(KEY_PIN_2, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(KEY_PIN_3, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(BUZZER_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(MOTER_PIN, PIN_MODE_OUTPUT);

    LOG_I("System initialization started...");

    /* 创建内核同步对象 */
    event_pca = rt_event_create("thread_pca", RT_IPC_FLAG_FIFO);
    rt_mutex_init(&sensor_lock, "sensor_lock", RT_IPC_FLAG_FIFO);

    /* 启动各传感器及外设线程 */
    thread_pca = rt_thread_create("thread_pca", thread_pca_entry, NULL, 1024, 15, 5);
    if(thread_pca != RT_NULL) rt_thread_startup(thread_pca);

    thread_aht21 = rt_thread_create("thread_aht21", thread_aht21_entry, NULL, 640, 13, 5);
    if(thread_aht21 != RT_NULL) rt_thread_startup(thread_aht21);

    thread_ap3216c = rt_thread_create("thread_ap3216c", thread_ap3216c_entry, NULL, 768, 12, 5);
    if(thread_ap3216c != RT_NULL) rt_thread_startup(thread_ap3216c);

    thread_co = rt_thread_create("thread_co", thread_co_entry, NULL, 256, 14, 5);
    if(thread_co != RT_NULL) rt_thread_startup(thread_co);

    rt_thread_t tid = rt_thread_create("hb_send", heartbeat_thread, RT_NULL, 256, 12, 10);
    if(tid != RT_NULL) rt_thread_startup(tid);

    /* 启动自定义定时发布线程（注意：这里只负责定时上报数据，不负责初始化MQTT） */
    thread_mqtt = rt_thread_create("thread_mqtt", thread_mqtt_entry, NULL, 2048, 16, 5);
    if(thread_mqtt != RT_NULL) rt_thread_startup(thread_mqtt);

    /* UI 线程 */
    thread_lvgl_my = rt_thread_create("thread_lvgl_my", thread_lvgl__my_entry, NULL, 3072, 11, 100);
    if(thread_lvgl_my != RT_NULL) rt_thread_startup(thread_lvgl_my);

    thread_k210 = rt_thread_create("thread_k210", thread_k210_entry, NULL, 512, 15, 5);
    if(thread_k210 != RT_NULL) rt_thread_startup(thread_k210);

    /* 给底层驱动和硬件模块留出足够的稳定初始化时间 */
    rt_thread_mdelay(2000);

    /* 初始化并配置 BLE 从机 */
    rw007_ble_ntf_handle_cb_reg(ble_notify_cb);
    rw007_ble_init(RW007_BLE_INIT_ROLE_PERIPHERAL);
    rt_thread_mdelay(500);
    rw007_ble_cfgwifi(0);  // 开启无限广播
    LOG_I("[SLAVE] BLE Advertising started.");

    /* 启动 Wi-Fi 自动连接 */
    if (wifi_auto_connect() != RT_EOK)
    {
        LOG_E("Failed to start WiFi auto-connection logic.");
    }

    /* 跌倒检测主循环 */
    rt_uint8_t f = 0;
    while (1)
    {
        if (LD2024() == 1)
        {
            f = 1;
            rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
            g_sensor.fall = f;
            rt_mutex_release(&sensor_lock);

            rt_pin_write(BUZZER_PIN, PIN_HIGH);
            rt_thread_mdelay(1000);  // 蜂鸣器鸣叫 1 秒
            rt_pin_write(BUZZER_PIN, PIN_LOW);
        }
        else
        {
            f = 0;
            rt_mutex_take(&sensor_lock, RT_WAITING_FOREVER);
            g_sensor.fall = f;
            rt_mutex_release(&sensor_lock);
        }
        rt_thread_mdelay(100); // 100ms 周期侦测
    }

    return 0;
}
