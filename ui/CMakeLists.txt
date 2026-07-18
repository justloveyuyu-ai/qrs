SET(SOURCES screens/ui_Screen1.c
    screens/ui_Screen3.c
    screens/ui_Screen2.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    images/ui_img_img_202605125930_240x240_png.c
    images/ui_img_733534975.c
    images/ui_img_1080440408.c
    fonts/ui_font_Font16.c)

add_library(ui ${SOURCES})
