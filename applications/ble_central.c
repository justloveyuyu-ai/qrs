#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "spi_ble_rw007.h"
#include "spi_wifi_rw007.h"

#define DBG_TAG "ble_central"
#define DBG_LVL         DBG_LOG
#include <rtdbg.h>

/* LED 引脚 */
#define PIN_LED_R              GET_PIN(F, 12)

/* 目标从机设备名称（NULL 表示扫描所有设备） */
#define TARGET_DEVICE_NAME     "RW007"

/* 扫描状态 */
static rt_bool_t g_scanning = RT_FALSE;

/* ==================== BLE 回调处理 ==================== */

static void ble_resp_cb(rt_uint16_t resp_type, void *data, rt_uint16_t len)
{
    switch (resp_type) {
    case RW007_BLE_RSP_TYPE_INIT:
        LOG_I("[CENTRAL] BLE Init OK, role: CENTRAL");
        break;
    case RW007_BLE_RSP_TYPE_ADDR_GET:
        if (len >= 6) {
            rt_uint8_t *addr = (rt_uint8_t *)data;
            LOG_I("[CENTRAL] My MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                  addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
        }
        break;
    default:
        LOG_D("[CENTRAL] Resp type:%d, len:%d", resp_type, len);
        break;
    }
}

static void ble_notify_cb(rt_uint16_t ntf_type, void *data, rt_uint16_t len)
{
    switch (ntf_type) {
    case RW007_BLE_NTF_TYPE_DISC: {
        /* 扫描发现设备 */
        struct ble_gap_disc_desc *disc_desc = (struct ble_gap_disc_desc *)data;

        /* 提取设备名称 */
        const char *name = "Unknown";
        if (disc_desc->data && disc_desc->length_data > 0) {
            /* 广播数据格式解析：寻找设备名称字段 (AD type 0x09) */
            rt_uint8_t *adv_data = disc_desc->data;
            rt_uint8_t adv_len = disc_desc->length_data;
            rt_uint8_t i = 0;

            while (i < adv_len) {
                rt_uint8_t field_len = adv_data[i];
                rt_uint8_t field_type = adv_data[i + 1];

                if (field_type == 0x09 && field_len > 1) {  // 完整名称
                    name = (const char *)&adv_data[i + 2];
                    break;
                } else if (field_type == 0x08 && field_len > 1) {  // 短名称
                    name = (const char *)&adv_data[i + 2];
                    break;
                }

                i += field_len + 1;
            }
        }

        LOG_I("[CENTRAL] Found device: [%s] MAC: %02X:%02X:%02X:%02X:%02X:%02X RSSI: %d dBm",
              name,
              disc_desc->addr.val[5], disc_desc->addr.val[4], disc_desc->addr.val[3],
              disc_desc->addr.val[2], disc_desc->addr.val[1], disc_desc->addr.val[0],
              disc_desc->rssi);

        /* 如果设置了目标设备名称，检查是否匹配 */
        if (TARGET_DEVICE_NAME != NULL) {
            if (rt_strstr(name, TARGET_DEVICE_NAME) != NULL) {
                LOG_I("[CENTRAL] Found target device: %s", name);
                /* 可以在这里添加连接逻辑 */
            }
        }
        break;
    }

    case RW007_BLE_NTF_TYPE_CONNECT: {
        struct rw007_ble_gap_event_connect *connect_event = (struct rw007_ble_gap_event_connect *)data;
        struct rw007_ble_conn_desc *conn_desc = (struct rw007_ble_conn_desc *)(connect_event + 1);

        LOG_I("[CENTRAL] *** CONNECTED to SLAVE ***");
        LOG_I("[CENTRAL] Conn Handle: %d", connect_event->conn_handle);
        LOG_I("[CENTRAL] Peer MAC: %02X:%02X:%02X:%02X:%02X:%02X",
              conn_desc->peer_id_addr[5], conn_desc->peer_id_addr[4], conn_desc->peer_id_addr[3],
              conn_desc->peer_id_addr[2], conn_desc->peer_id_addr[1], conn_desc->peer_id_addr[0]);

        rt_pin_write(PIN_LED_R, PIN_LOW);  // 连接成功 LED 常亮
        break;
    }

    case RW007_BLE_NTF_TYPE_DISCONN:
        LOG_W("[CENTRAL] *** DISCONNECTED ***");
        rt_pin_write(PIN_LED_R, PIN_HIGH);
        break;

    case RW007_BLE_NTF_TYPE_NOTIFY_RX: {
        struct rw007_ble_gap_event_notify_rx *notify_rx = (struct rw007_ble_gap_event_notify_rx *)data;
        LOG_I("[CENTRAL] Received %d bytes from slave", notify_rx->length_data);
        if (notify_rx->length_data > 0) {
            rt_uint8_t *rx_data = (rt_uint8_t *)(notify_rx + 1);
            LOG_HEX("ble_rx", 16, rx_data, notify_rx->length_data);
        }
        break;
    }

    case RW007_BLE_NTF_TYPE_DISC_COMPLETE: {
        LOG_I("[CENTRAL] Scan complete");
        g_scanning = RT_FALSE;
        break;
    }

    default:
        LOG_D("[CENTRAL] Notify type:%d, len:%d", ntf_type, len);
        break;
    }
}

/* ==================== LED 状态指示线程 ==================== */

static void led_indicator_thread(void *parameter)
{
    while (1) {
        if (!g_scanning) {
            /* 未扫描：LED 快闪 */
            rt_pin_write(PIN_LED_R, PIN_LOW);
            rt_thread_mdelay(100);
            rt_pin_write(PIN_LED_R, PIN_HIGH);
            rt_thread_mdelay(100);
        } else {
            /* 扫描中：LED 慢闪 */
            rt_pin_write(PIN_LED_R, PIN_LOW);
            rt_thread_mdelay(500);
            rt_pin_write(PIN_LED_R, PIN_HIGH);
            rt_thread_mdelay(500);
        }
    }
}

/* ==================== 主函数 ==================== */

int ble_central_main(void)
{
    LOG_I("========================================");
    LOG_I("RW007 BLE CENTRAL (MASTER MODE)");
    LOG_I("Target device filter: %s", TARGET_DEVICE_NAME ? TARGET_DEVICE_NAME : "All devices");
    LOG_I("========================================");

    /* 初始化 LED */
    rt_pin_mode(PIN_LED_R, PIN_MODE_OUTPUT);
    rt_pin_write(PIN_LED_R, PIN_HIGH);

    /* 等待 RW007 驱动初始化 */
    LOG_I("[CENTRAL] Waiting for RW007 driver init...");
    rt_thread_mdelay(3000);

    /* 注册 BLE 回调 */
    LOG_I("[CENTRAL] Registering BLE callbacks...");
    rw007_ble_resp_handle_cb_reg(ble_resp_cb);
    rw007_ble_ntf_handle_cb_reg(ble_notify_cb);
    rt_thread_mdelay(500);

    /* 初始化 BLE 为主机模式 */
    LOG_I("[CENTRAL] Initializing BLE as CENTRAL...");
    rw007_ble_init(RW007_BLE_INIT_ROLE_CENTRAL);
    rt_thread_mdelay(1000);

    /* 获取自身 MAC */
    LOG_I("[CENTRAL] Getting device address...");
    rw007_ble_addr_get();
    rt_thread_mdelay(500);

    /* 开始扫描 BLE 设备 */
    LOG_I("[CENTRAL] Starting BLE scan...");
    struct rw007_ble_scan_params scan_params;
    scan_params.limited = 0;     // 非限定发现模式
    scan_params.passive = 0;     // 主动扫描模式
    scan_params.filter = 0;      // 禁用过滤
    scan_params.duration = 0;    // 持续扫描（0表示无限时长）
    scan_params.interval = 100;  // 扫描间隔（单位：ms）
    scan_params.window = 50;     // 扫描窗口（单位：ms）
    rw007_ble_scan(&scan_params);
    g_scanning = RT_TRUE;

    LOG_I("[CENTRAL] BLE scanning started, looking for devices...");

    /* 创建 LED 指示线程 */
    rt_thread_t tid = rt_thread_create("led_ind", led_indicator_thread, RT_NULL,
                                       512, 14, 10);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("[CENTRAL] LED indicator thread created");
    }

    while (1) {
        rt_thread_mdelay(5000);
        if (g_scanning) {
            LOG_I("[CENTRAL] Still scanning... (uptime: %ds)",
                  rt_tick_get() / RT_TICK_PER_SECOND);
        }
    }

    return 0;
}
