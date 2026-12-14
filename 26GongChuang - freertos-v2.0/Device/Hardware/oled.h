/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       oled.c/h
  * @brief      0.96 inch oled use SSD1306 driver. the file includes oled initialization function,
  *             and some OLED setting function, GRAM operate function, oled show num ,char and string function,
  *             show RoboMaster LOGO function.
  *             0.96OLEDʹӃSSD1306ǽ¶¯Ʒ£¬±¾΄¼þ°üÀ¨³õʼ»¯º¯ʽҔ¼°Ƥ˻OLEDɨփº¯ʽ£¬ GRAM²ٗ÷º¯ʽ£¬oledϔʾʽז£¬ז·û£¬ז·û´®º¯ʽ
  *             Ҕ¼°ϔʾRoboMaster LOGOº¯ʽ
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef OLED_H
#define OLED_H
#include "bsp.h"


// the I2C address of oled
#define OLED_I2C_ADDRESS    0x78

//the resolution of oled   128*64
#define MAX_COLUMN      128
#define MAX_ROW         64

#define X_WIDTH         MAX_COLUMN
#define Y_WIDTH         MAX_ROW

#define OLED_CMD        0x00
#define OLED_DATA       0x01

/* 完整刷新次数与I2C错误次数，供Keil Watch查看。 */
extern volatile uint32_t oled_refresh_count;
extern volatile uint32_t oled_i2c_error_count;
/* 文本格式超出21列时计数并显示错误码，不在屏上显示半截数据。 */
extern volatile uint32_t oled_text_overflow_count;

#define CHAR_SIZE_WIDTH 6U
#define CHAR_SIZE_HIGHT 12U
/* 黄蓝屏前16像素为黄色区：首行y=0，后四行y=16/28/40/52。 */
#define OLED_TEXT_HEADER_HEIGHT 16U
/* 首行下方留4像素空白，21列、5行仍完整放入128x64屏幕。 */
#define OLED_TEXT_COLS (X_WIDTH / CHAR_SIZE_WIDTH)
#define OLED_TEXT_ROWS (1U + (Y_WIDTH - OLED_TEXT_HEADER_HEIGHT) / CHAR_SIZE_HIGHT)


typedef enum
{
    PEN_CLEAR = 0x00,
    PEN_WRITE = 0x01,
    PEN_INVERSION= 0x02,
}pen_typedef;



/**
  * @brief          initialize the oled device
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          ³õʼ»¯OLEDģ¿飬
  * @param[in]      none
  * @retval         none
  */
extern void OLED_init(void);


/**
  * @brief          turn on OLED display
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          ´򿪏LEDϔʾ
  * @param[in]      none
  * @retval         none
  */
extern void OLED_display_on(void);


/**
  * @brief          turn off OLED display
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          ¹رՏLEDϔʾ
  * @param[in]      none
  * @retval         none
  */
extern void OLED_display_off(void);


/**
  * @brief          operate the graphic ram(size: 128*8 char)
  * @param[in]      pen: the type of operate.
                    PEN_CLEAR: set ram to 0x00
                    PEN_WRITE: set ram to 0xff
                    PEN_INVERSION: bit inversion 
  * @retval         none
  */
/**
  * @brief          ²ٗ÷GRAMĚ´樱28*8charʽש)
  * @param[in]      pen: ²ٗ÷ÀЍ.
                    PEN_CLEAR: ɨփΪ0x00
                    PEN_WRITE: ɨփΪ0xff
                    PEN_INVERSION: °´λȡ·´
  * @retval         none
  */
extern void OLED_operate_gram(pen_typedef pen);


/**
  * @brief          cursor set to (x,y) point
  * @param[in]      x:X-axis, from 0 to 127
  * @param[in]      y:Y-axis, from 0 to 7
  * @retval         none
  */
/**
  * @brief          ɨփ¹ⱪưµ㨸,y)
  * @param[in]      x:x֡, ´Ӡ0 µ½ 127
  * @param[in]      y:y֡, ´Ӡ0 µ½ 7
  * @retval         none
  */
extern void OLED_set_pos(uint8_t x, uint8_t y);


/**
  * @brief          draw one bit of graphic raw, operate one point of screan(128*64)
  * @param[in]      x: x-axis, [0, X_WIDTH-1]
  * @param[in]      y: y-axis, [0, Y_WIDTH-1]
  * @param[in]      pen: type of operation,
                        PEN_CLEAR: set (x,y) to 0
                        PEN_WRITE: set (x,y) to 1
                        PEN_INVERSION: (x,y) value inversion 
  * @retval         none
  */
/**
  * @brief          ²ٗ÷GRAM֐µĒ»¸öλ£¬Ϡµ±Ӛ²ٗ÷ƁĻµĒ»¸öµ㊠ * @param[in]      x:x֡,  [0,X_WIDTH-1]
  * @param[in]      y:y֡,  [0,Y_WIDTH-1]
  * @param[in]      pen: ²ٗ÷ÀЍ,
                        PEN_CLEAR: ɨփ (x,y) µ㎪ 0
                        PEN_WRITE: ɨփ (x,y) µ㎪ 1
                        PEN_INVERSION: (x,y) ֵ·´ת
  * @retval         none
  */
extern void OLED_draw_point(int16_t x, int16_t y, pen_typedef pen);


/**
  * @brief          draw a line from (x1, y1) to (x2, y2)
  * @param[in]      x1: the start point of line
  * @param[in]      y1: the start point of line
  * @param[in]      x2: the end point of line
  * @param[in]      y2: the end point of line
  * @param[in]      pen: type of operation,PEN_CLEAR,PEN_WRITE,PEN_INVERSION.
  * @retval         none
  */
/**
  * @brief          »­һ̵ֱϟ£¬´Өx1,y1)µ½(x2,y2)
  * @param[in]      x1: ưµ㊠ * @param[in]      y1: ưµ㊠ * @param[in]      x2: ֕µ㊠ * @param[in]      y2: ֕µ㊠ * @param[in]      pen: ²ٗ÷ÀЍ,PEN_CLEAR,PEN_WRITE,PEN_INVERSION.
  * @retval         none
  */
extern void OLED_draw_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, pen_typedef pen);


/**
  * @brief          show a character
  * @param[in]      row: start row of character
  * @param[in]      col: start column of character
  * @param[in]      chr: the character ready to show
  * @retval         none
  */
/**
  * @brief          ϔʾһ¸öז·û
  * @param[in]      row: ז·ûµĿªʼА
  * @param[in]      col: ז·ûµĿªʼÁЊ  * @param[in]      chr: ז·û
  * @retval         none
  */
extern void OLED_show_char(uint8_t row, uint8_t col, uint8_t chr);

/**
  * @brief          show a character string
  * @param[in]      row: row of character string begin
  * @param[in]      col: column of character string begin
  * @param[in]      chr: the pointer to character string
  * @retval         none
  */
/**
  * @brief          ϔʾһ¸öז·û´®
  * @param[in]      row: ז·û´®µĿªʼА
  * @param[in]      col: ז·û´®µĿªʼÁЊ  * @param[in]      chr: ז·û´®
  * @retval         none
  */
extern void OLED_show_string(uint8_t row, uint8_t col, uint8_t *chr);

/* 整行显示：最多21个ASCII字符，不跨行；不足21列自动补空格清残影。 */
extern void OLED_show_line(uint8_t row, const char *text);

/**
  * @brief          formatted output in oled 128*64
  * @param[in]      row: row of character string begin, 0 <= row <= 4;
  * @param[in]      col: column of character string begin, 0 <= col <= 20;
  * @param          *fmt: the pointer to format character string
  * @note           if the character length is more than one row at a time, the extra characters will be truncated
  * @retval         none
  */
/**
  * @brief          ¸񊽊䳶
  * @param[in]      row: ¿ªʼÁУ¬0 <= row <= 4;
  * @param[in]      col: ¿ªʼА£¬ 0 <= col <= 20;
  * @param[in]      *fmt:¸񊽻¯ʤ³öז·û´®
  * @note           ȧ¹ûז·û´®³¤¶ȴ󓚒»А£¬¶µėַû»ỻА
  * @retval         none
  */
extern void OLED_printf(uint8_t row, uint8_t col, const char *fmt,...);

/**
  * @brief          send the data of gram to oled sreen
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          ·¢ˍʽ¾ݵ½OLEDµćRAM
  * @param[in]      none
  * @retval         none
  */
extern void OLED_refresh_gram(void);


/**
  * @brief          show the logo of RoboMaster
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          ϔʾRMµČOGO
  * @param[in]      none
  * @retval         none
  */
extern void OLED_LOGO(void);
#endif
