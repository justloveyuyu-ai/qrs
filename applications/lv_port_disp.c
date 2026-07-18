#include <lvgl.h>
#include <rtdevice.h>
#include "drv_lcd.h"

#define LCD_DEVICE_NAME "lcd"

#define MY_DISP_HOR_RES 240
#define MY_DISP_VER_RES 240

static rt_device_t lcd_dev = RT_NULL;

static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p)
{
    uint16_t x1 = area->x1;
    uint16_t y1 = area->y1;
    uint16_t x2 = area->x2 >= MY_DISP_HOR_RES ? (MY_DISP_HOR_RES - 1) : area->x2;
    uint16_t y2 = area->y2 >= MY_DISP_VER_RES ? (MY_DISP_VER_RES - 1) : area->y2;

    lcd_fill_array(x1, y1, x2, y2, (void *)color_p);

    lv_disp_flush_ready(drv);
}

void lv_port_disp_init(void)
{
    rt_err_t result;

    lcd_dev = rt_device_find(LCD_DEVICE_NAME);
    if (lcd_dev == RT_NULL)
    {
        rt_kprintf("can't find lcd device!\n");
        return;
    }

    result = rt_device_init(lcd_dev);
    if (result != RT_EOK)
    {
        rt_kprintf("lcd device init failed!\n");
        return;
    }

    rt_device_open(lcd_dev, RT_DEVICE_FLAG_RDWR);

    static lv_disp_draw_buf_t draw_buf;
    static lv_color_t buf1[MY_DISP_HOR_RES * 10];
    static lv_color_t buf2[MY_DISP_HOR_RES * 10];

    lv_disp_draw_buf_init(&draw_buf, buf1, buf2, MY_DISP_HOR_RES * 10);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = MY_DISP_HOR_RES;
    disp_drv.ver_res = MY_DISP_VER_RES;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &draw_buf;
    disp_drv.direct_mode = 0;
    disp_drv.full_refresh = 0;
    lv_disp_drv_register(&disp_drv);

    rt_kprintf("lvgl display initialized\n");
}
