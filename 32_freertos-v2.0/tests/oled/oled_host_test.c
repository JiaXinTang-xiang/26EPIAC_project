/* 使用真实oled.c和字库，模拟SSD1306页寻址，检查每个像素和传输中断恢复。
 * 工程根目录运行：
 * gcc -std=c99 -Itests/oled -IDevice/Hardware tests/oled/oled_host_test.c Device/Hardware/oled.c -o tests/oled/oled_host_test.exe
 * ./tests/oled/oled_host_test.exe
 */
#include "oled.h"
#include <stdio.h>
#include <string.h>

I2C_HandleTypeDef hi2c2;
extern const unsigned char asc2_1206[95][12];

static uint8_t screen[8][128], expected[8][128];
static uint8_t page, column, mode = 2, parameter;
static unsigned data_calls, fail_data_at, fail_address_once;
static unsigned checks, failures;

static void check(int ok, const char *name)
{
    checks++;
    if (!ok) failures++;
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
}

static void command(uint8_t value)
{
    if (parameter)
    {
        if (parameter == 0x20) mode = value & 3;
        parameter = 0;
    }
    else if (value == 0x20 || value == 0x81 || value == 0xA8 ||
             value == 0xD3 || value == 0xD5 || value == 0xD9 ||
             value == 0xDA || value == 0xDB || value == 0x8D)
        parameter = value;
    else if (mode == 2 && value >= 0xB0 && value <= 0xB7)
        page = value & 7;
    else if (mode == 2 && value <= 0x0F)
        column = (column & 0xF0) | value;
    else if (mode == 2 && value >= 0x10 && value <= 0x1F)
        column = (column & 0x0F) | ((value & 0x0F) << 4);
}

static void put_data(uint8_t value)
{
    if (column < 128) screen[page][column] = value;
    column = (column + 1) & 127;
    if (mode == 0 && column == 0) page = (page + 1) & 7;
}

HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *handle,
                                        uint16_t address, uint8_t *data,
                                        uint16_t size, uint32_t timeout)
{
    unsigned i;
    (void)handle;
    (void)timeout;
    if (address != 0x78 || size < 2) return HAL_ERROR;
    if (data[0] == 0x00)
    {
        if (fail_address_once)
        {
            fail_address_once = 0;
            return HAL_ERROR;
        }
        for (i = 1; i < size; i++) command(data[i]);
    }
    else if (data[0] == 0x40)
    {
        data_calls++;
        if (fail_data_at && data_calls == fail_data_at)
        {
            /* 模拟发送了一部分数据后超时；下一帧必须重新定位。 */
            for (i = 1; i < size && i <= 8; i++) put_data(data[i]);
            return HAL_TIMEOUT;
        }
        for (i = 1; i < size; i++) put_data(data[i]);
    }
    else return HAL_ERROR;
    return HAL_OK;
}

/* 独立参考：每个字形6列，每列两个字节、高位在上，共12像素。 */
static void reference_line(unsigned row, const char *text)
{
    unsigned col, x, y;
    unsigned top = row ? 16 + (row - 1) * 12 : 0;
    for (col = 0; col < 21; col++)
    {
        unsigned ch = *text ? (unsigned char)*text++ : ' ';
        if (ch < ' ' || ch > '~') ch = '?';
        for (x = 0; x < 6; x++)
        {
            for (y = 0; y < 12; y++)
            {
                unsigned yy = top + y, xx = col * 6 + x;
                uint8_t bit = (uint8_t)(1U << (yy & 7));
                uint8_t byte = asc2_1206[ch - ' '][x * 2 + y / 8];
                if (byte & (0x80U >> (y & 7))) expected[yy / 8][xx] |= bit;
                else expected[yy / 8][xx] &= (uint8_t)~bit;
            }
        }
    }
}

static void clear_frame(void)
{
    OLED_operate_gram(PEN_CLEAR);
    memset(expected, 0, sizeof(expected));
}

static void save_preview(const char *path)
{
    unsigned x, y;
    FILE *file = fopen(path, "wb");
    if (!file) return;
    fprintf(file, "P6\n128 64\n255\n");
    for (y = 0; y < 64; y++)
        for (x = 0; x < 128; x++)
        {
            unsigned char rgb[3] = {0, 0, 0};
            if (screen[y / 8][x] & (1U << (y & 7)))
            {
                rgb[0] = y < 16 ? 255 : 0;
                rgb[1] = y < 16 ? 220 : 210;
                rgb[2] = y < 16 ? 0 : 255;
            }
            fwrite(rgb, 1, 3, file);
        }
    fclose(file);
}

int main(int argc, char **argv)
{
    unsigned ch, row, bad_glyphs = 0;
    uint32_t refresh_before, errors_before;
    char text[22];

    OLED_init();
    check(mode == 2, "initialization selects page addressing (20h,02h)");
    check(OLED_TEXT_COLS == 21 && OLED_TEXT_ROWS == 5, "21 columns, 5 rows");
    for (row = 0; row < 5; row++)
        for (ch = ' '; ch <= '~'; ch++)
        {
            clear_frame();
            memset(text, (int)ch, 21);
            text[21] = 0;
            OLED_show_line((uint8_t)row, text);
            reference_line(row, text);
            OLED_refresh_gram();
            if (memcmp(screen, expected, sizeof(screen))) bad_glyphs++;
        }
    check(bad_glyphs == 0, "95 glyphs x 5 rows x 21 columns, exact pixels and color zones");
    if (bad_glyphs) printf("  mismatched glyph rows: %u\n", bad_glyphs);

    clear_frame();
    OLED_show_line(4, "ABCDEFGHIJKLMNOPQRSTU");
    OLED_show_line(4, "1");
    reference_line(4, "1");
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "shorter text removes all old characters");
    OLED_show_line(4, "");
    reference_line(4, "");
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "blank line fully clears final row");

    OLED_show_line(5, "OUT");
    OLED_show_char(0, 21, 'X');
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "out-of-range text does not touch display");
    OLED_draw_point(127, 63, PEN_WRITE);
    OLED_refresh_gram();
    check(screen[7][127] == 0x80, "bottom-right pixel (127,63) remains accessible");

    clear_frame();
    OLED_show_line(0, "P+180 R-180 Y-180.0");
    OLED_show_line(1, "T:+180.0 A:-180.0");
    OLED_show_line(2, "E:+180.0 Kp:0.50");
    OLED_show_line(3, "D:4294967295mm");
    OLED_show_line(4, "READY K1");
    refresh_before = oled_refresh_count;
    errors_before = oled_i2c_error_count;
    data_calls = 0;
    fail_data_at = 3;
    OLED_refresh_gram();
    check(data_calls == 3 && oled_refresh_count == refresh_before &&
          oled_i2c_error_count == errors_before + 1, "partial transfer aborts frame without reporting success");
    fail_data_at = 0;
    reference_line(0, "P+180 R-180 Y-180.0");
    reference_line(1, "T:+180.0 A:-180.0");
    reference_line(2, "E:+180.0 Kp:0.50");
    reference_line(3, "D:4294967295mm");
    reference_line(4, "READY K1");
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "next frame recovers all pages after partial transfer");

    data_calls = 0;
    fail_address_once = 1;
    refresh_before = oled_refresh_count;
    OLED_refresh_gram();
    check(data_calls == 0 && oled_refresh_count == refresh_before, "address failure sends no display data");
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "next frame recovers after address failure");

    clear_frame();
    OLED_show_line(0, "RUN V:50");
    OLED_show_line(1, "T:  -1.9 A:  -2.9");
    OLED_show_line(2, "E:  +1.0 U: -1.0");
    OLED_show_line(3, "R: 51.0 L: 49.0");
    OLED_show_line(4, "SET RPM Kp:-1.00");
    reference_line(0, "RUN V:50");
    reference_line(1, "T:  -1.9 A:  -2.9");
    reference_line(2, "E:  +1.0 U: -1.0");
    reference_line(3, "R: 51.0 L: 49.0");
    reference_line(4, "SET RPM Kp:-1.00");
    OLED_refresh_gram();
    check(!memcmp(screen, expected, sizeof(screen)), "simple heading screen fits color zones and all five rows");
    save_preview(argc > 1 ? argv[1] : "tests/oled/oled-preview.ppm");
    printf("%u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
