#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>
#include <stdio.h>
#include <LD2024.h>
#include <rtdbg.h>
#include "sensor_data.h"

/* 报警引脚定义 */
#define ALARM_LED_PIN            GET_PIN(A, 5)   // LED 报警引脚
#define ALARM_BUZZER_PIN         BUZZER_PIN      // 使用 sensor_data.h 中定义的蜂鸣器引脚

#define DEV_UART_NAME       "uart3"
#define RADAR_BAUD          115200

#define CFG_HEAD_0          0xFD
#define CFG_HEAD_1          0xFC
#define CFG_HEAD_2          0xFB
#define CFG_HEAD_3          0xFA
#define CFG_TAIL_0          0x04
#define CFG_TAIL_1          0x03
#define CFG_TAIL_2          0x02
#define CFG_TAIL_3          0x01

#define ENG_HEAD_0          0xF4
#define ENG_HEAD_1          0xF3
#define ENG_HEAD_2          0xF2
#define ENG_HEAD_3          0xF1
#define ENG_TAIL_0          0xF8
#define ENG_TAIL_1          0xF7
#define ENG_TAIL_2          0xF6
#define ENG_TAIL_3          0xF5

#define ENG_DATA_LEN        131
#define ENG_FRAME_TOTAL     (4 + 2 + ENG_DATA_LEN + 4)
#define GATE_NUM            16

/* ========== 超宽松参数 ========== */
#define DIST_STAND_MIN      60
#define DIST_STAND_MAX      250
#define DIST_FALL_MAX       100
#define DIST_DROP_CM        30
#define MOV_ACTIVE          10000
#define STA_MIN             15000
#define FALL_CONFIRM_MS     300
#define LEAVE_TIMEOUT_MS    3000
#define HIST_SIZE           16

typedef struct
{
    rt_uint32_t total_mov;
    rt_uint32_t total_sta;
    rt_uint16_t dist;
    rt_tick_t tick;
} radar_frame_t;

typedef enum
{
    ST_NOBODY = 0,
    ST_PRESENT,
    ST_ACTIVE,
    ST_SUSPECT,
    ST_FALLEN
} fall_state_t;

static rt_device_t serial;
static struct rt_semaphore rx_sem;

static radar_frame_t history[HIST_SIZE];
static int hist_w = 0;
static int hist_count = 0;

static fall_state_t fall_state = ST_NOBODY;
static rt_tick_t state_enter_tick = 0;
static rt_tick_t last_active_tick = 0;

static rt_bool_t alarm_on = RT_FALSE;

static const char *state_name(fall_state_t s)
{
    switch (s)
    {
    case ST_NOBODY: return "NOBODY";
    case ST_PRESENT: return "PRESENT";
    case ST_ACTIVE: return "ACTIVE";
    case ST_SUSPECT: return "SUSPECT";
    case ST_FALLEN: return "FALLEN";
    default: return "UNKNOWN";
    }
}

static rt_err_t radar_rx_ind(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&rx_sem);
    return RT_EOK;
}

static void radar_send_raw(const rt_uint8_t *data, rt_size_t len)
{
    if (serial)
        rt_device_write(serial, 0, data, len);
}

static void radar_flush_rx(void)
{
    rt_uint8_t tmp[64];
    while (rt_device_read(serial, 0, tmp, sizeof(tmp)) > 0);
}

static int parse_ack_frame(const rt_uint8_t *buf, rt_size_t len)
{
    for (int i = 0; i <= (int)(len - 14); i++)
    {
        if (buf[i] == CFG_HEAD_0 &&
            buf[i + 1] == CFG_HEAD_1 &&
            buf[i + 2] == CFG_HEAD_2 &&
            buf[i + 3] == CFG_HEAD_3)
        {
            return (buf[i + 8] | (buf[i + 9] << 8));
        }
    }
    return -1;
}

static int radar_wait_ack(rt_uint8_t *buf, rt_size_t size, rt_int32_t timeout_ms)
{
    rt_size_t rx_len = 0;
    rt_tick_t timeout = rt_tick_get() +
                        rt_tick_from_millisecond(timeout_ms);

    while (rt_tick_get() < timeout)
    {
        if (rt_sem_take(&rx_sem,
                         rt_tick_from_millisecond(10)) == RT_EOK)
        {
            rx_len += rt_device_read(serial,
                                     0,
                                     &buf[rx_len],
                                     size - rx_len);

            int ack = parse_ack_frame(buf, rx_len);
            if (ack >= 0)
                return ack;
        }
    }
    return -1;
}

static void cmd_enable(void)
{
    static const rt_uint8_t cmd[] =
    {
        0xFD,0xFC,0xFB,0xFA,
        0x04,0x00,
        0xFF,0x00,0x01,0x00,
        0x04,0x03,0x02,0x01
    };
    radar_send_raw(cmd, sizeof(cmd));
}

static void cmd_eng_mode(void)
{
    static const rt_uint8_t cmd[] =
    {
        0xFD,0xFC,0xFB,0xFA,
        0x08,0x00,
        0x12,0x00,0x00,0x00,
        0x04,0x00,0x00,0x00,
        0x04,0x03,0x02,0x01
    };
    radar_send_raw(cmd, sizeof(cmd));
}

static void cmd_end(void)
{
    static const rt_uint8_t cmd[] =
    {
        0xFD,0xFC,0xFB,0xFA,
        0x02,0x00,
        0xFE,0x00,
        0x04,0x03,0x02,0x01
    };
    radar_send_raw(cmd, sizeof(cmd));
}

static void alarm_init(void)
{
    rt_pin_mode(ALARM_LED_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(ALARM_BUZZER_PIN, PIN_MODE_OUTPUT);

    rt_pin_write(ALARM_LED_PIN, PIN_LOW);
    rt_pin_write(ALARM_BUZZER_PIN, PIN_LOW);
}

static void alarm_trigger(void)
{
    if (alarm_on) return;

    alarm_on = RT_TRUE;
    rt_pin_write(ALARM_LED_PIN, PIN_HIGH);
    rt_pin_write(ALARM_BUZZER_PIN, PIN_HIGH);

    LOG_E("FALL DETECTED");
}

static void alarm_clear(void)
{
    if (!alarm_on) return;

    alarm_on = RT_FALSE;
    rt_pin_write(ALARM_LED_PIN, PIN_LOW);
    rt_pin_write(ALARM_BUZZER_PIN, PIN_LOW);

    LOG_I("Alarm cleared");
}

static radar_frame_t *hist_get(int ago)
{
    int idx = (hist_w - 1 - ago + HIST_SIZE) % HIST_SIZE;
    return &history[idx];
}

static rt_bool_t check_near(void)
{
    if (hist_count < 6)
        return RT_FALSE;

    for (int i = 0; i < 6; i++)
    {
        if (hist_get(i)->dist > DIST_FALL_MAX)
            return RT_FALSE;
    }

    return RT_TRUE;
}

static void parse_engineering(
        const rt_uint8_t *frame,
        radar_frame_t *out)
{
    rt_memset(out, 0, sizeof(radar_frame_t));

    out->dist = frame[7] | (frame[8] << 8);
    out->tick = rt_tick_get();

    for (int i = 0; i < GATE_NUM; i++)
    {
        int b = 9 + i * 4;

        out->total_mov +=
                frame[b] |
                (frame[b+1] << 8) |
                (frame[b+2] << 16) |
                (frame[b+3] << 24);
    }

    for (int i = 0; i < GATE_NUM; i++)
    {
        int b = 73 + i * 4;

        out->total_sta +=
                frame[b] |
                (frame[b+1] << 8) |
                (frame[b+2] << 16) |
                (frame[b+3] << 24);
    }
}

static void fall_detect_process(radar_frame_t *f)
{
    rt_tick_t now = f->tick;

    switch (fall_state)
    {
    case ST_NOBODY:
        LOG_E("not man!!!");
        if (f->total_sta > STA_MIN ||
            f->total_mov > MOV_ACTIVE)
        {
            fall_state = ST_PRESENT;
            state_enter_tick = now;
            last_active_tick = now;
        }

        break;

    case ST_PRESENT:
        LOG_E("have man!!!");
        if (f->total_mov > MOV_ACTIVE)
        {
            fall_state = ST_ACTIVE;
            state_enter_tick = now;
            last_active_tick = now;
        }
        else if (f->total_sta < STA_MIN * 0.3)
        {
            fall_state = ST_NOBODY;
        }
        break;

    case ST_ACTIVE:
    {
        LOG_E("palying!!!");
        if (f->total_mov > MOV_ACTIVE * 0.5)
            last_active_tick = now;

        if (hist_count >= 5)
        {
            radar_frame_t *prev = hist_get(5);
            int drop = prev->dist - f->dist;

            if (prev->dist > DIST_STAND_MIN &&
                f->dist < DIST_FALL_MAX &&
                drop > DIST_DROP_CM &&
                f->total_sta > STA_MIN * 0.2)
            {
                fall_state = ST_SUSPECT;
                state_enter_tick = now;
                break;
            }
        }

        if (f->total_mov < MOV_ACTIVE * 0.5 &&
            f->total_sta > STA_MIN)
        {
            fall_state = ST_PRESENT;
        }

        if (f->total_sta < STA_MIN * 0.3 &&
            (now - last_active_tick) >
            rt_tick_from_millisecond(LEAVE_TIMEOUT_MS))
        {
            fall_state = ST_NOBODY;
            alarm_clear();
        }
        break;
    }

    case ST_SUSPECT:
        LOG_E("mibey!!!");
        if (f->dist > DIST_STAND_MIN)
        {
            fall_state = ST_ACTIVE;
        }
        else if (f->total_sta < STA_MIN * 0.3)
        {
            fall_state = ST_NOBODY;
        }
        else if ((now - state_enter_tick) >=
                 rt_tick_from_millisecond(FALL_CONFIRM_MS))
        {
            if (check_near())
            {
                fall_state = ST_FALLEN;
                alarm_trigger();
            }
            else
            {
                fall_state = ST_ACTIVE;
            }
        }
        break;

    case ST_FALLEN:
        LOG_E("fall!!!");
        if (f->dist > DIST_STAND_MIN &&
            f->total_mov > MOV_ACTIVE)
        {
            fall_state = ST_ACTIVE;
            alarm_clear();
            last_active_tick = now;
        }
        else if (f->total_sta < STA_MIN * 0.3)
        {
            fall_state = ST_NOBODY;
            alarm_clear();
        }
        break;
    }
}

/* ================== LD2024 单次检测函数 ================== */
int LD2024(void)
{
    static rt_bool_t initialized = RT_FALSE;
    static rt_bool_t init_complete = RT_FALSE;
    rt_uint8_t rx_buf[512];
    rt_uint8_t ack_buf[64];
    rt_size_t rx_valid = 0;

    /* 第一次调用时初始化 */
    if (!initialized)
    {
        LOG_I("LD2024: Initializing...");

        /* 先初始化信号量 */
        rt_sem_init(&rx_sem, "radar_rx", 0, RT_IPC_FLAG_FIFO);

        /* 初始化报警引脚 */
        alarm_init();

        /* 查找并打开串口设备 */
        serial = rt_device_find(DEV_UART_NAME);
        if (!serial)
        {
            LOG_E("LD2024: uart3 not found!");
            return -1;
        }
        LOG_I("LD2024: uart3 found");

        struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;
        cfg.baud_rate = RADAR_BAUD;

        rt_device_open(serial, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_RDWR);
        rt_device_control(serial, RT_DEVICE_CTRL_CONFIG, &cfg);
        rt_device_set_rx_indicate(serial, radar_rx_ind);

        LOG_I("LD2024: UART configured, waiting 1s...");
        rt_thread_mdelay(1000);
        radar_flush_rx();

        /* 发送配置命令并等待响应 */
        LOG_I("LD2024: Sending cmd_enable...");
        cmd_enable();
        int ack_count = radar_wait_ack(ack_buf, sizeof(ack_buf), 500);
        LOG_I("LD2024: cmd_enable ack count: %d", ack_count);

        LOG_I("LD2024: Sending cmd_eng_mode...");
        cmd_eng_mode();
        ack_count = radar_wait_ack(ack_buf, sizeof(ack_buf), 500);
        LOG_I("LD2024: cmd_eng_mode ack count: %d", ack_count);

        LOG_I("LD2024: Sending cmd_end...");
        cmd_end();
        ack_count = radar_wait_ack(ack_buf, sizeof(ack_buf), 500);
        LOG_I("LD2024: cmd_end ack count: %d", ack_count);

        LOG_I("LD2024: Init complete, waiting for data...");
        initialized = RT_TRUE;
        init_complete = RT_TRUE;
        return 0;
    }

    /* 等待数据（最多等待 500ms）*/
    if (rt_sem_take(&rx_sem, rt_tick_from_millisecond(500)) != RT_EOK)
    {
        // 超时，无数据
        return 0;
    }

    /* 读取数据 */
    rx_valid = rt_device_read(serial, 0, rx_buf, sizeof(rx_buf));

    if (rx_valid > 0)
    {
        LOG_D("LD2024: Received %d bytes", rx_valid);

        /* 查找并解析帧 */
        for (int i = 0; i <= rx_valid - ENG_FRAME_TOTAL; i++)
        {
            if (rx_buf[i] == ENG_HEAD_0 &&
                rx_buf[i+1] == ENG_HEAD_1 &&
                rx_buf[i+2] == ENG_HEAD_2 &&
                rx_buf[i+3] == ENG_HEAD_3)
            {
                radar_frame_t frame;
                parse_engineering(&rx_buf[i], &frame);

                history[hist_w] = frame;
                hist_w = (hist_w + 1) % HIST_SIZE;

                if (hist_count < HIST_SIZE)
                    hist_count++;

                fall_detect_process(&frame);

                /* 检测到跌倒 */
                if (fall_state == ST_FALLEN)
                {
                    LOG_W("LD2024: Fall detected!");
                    return 1;
                }
                break;
            }
        }
    }

    return 0;  // 未检测到跌倒
}
