/* 用真实OLED驱动与字模逐像素复查Runmap页面，不加入Keil。 */
#define main LegacyOledMain
#include "../oled/oled_host_test.c"
#undef main
int main(void)
{
    char *args[]={"oled-test","tests/runmap/font-preview.ppm"};
    char text[64],path[128];unsigned pages=0,row;
    if(LegacyOledMain(2,args))return 1;
    FILE *input=fopen("tests/runmap/oled-frames.txt","r");
    if(!input)return 1;
    for(;;)
    {
        clear_frame();
        for(row=0;row<5;row++)
        {
            if(!fgets(text,sizeof(text),input))break;
            text[strcspn(text,"\r\n")]=0;
            check(strlen(text)<=21,"Runmap line fits 128px width");
            OLED_show_line((uint8_t)row,text);reference_line(row,text);
        }
        if(!row)break;
        check(row==5,"Runmap page has exactly five rows");
        if(row!=5)break;
        OLED_refresh_gram();
        check(!memcmp(screen,expected,sizeof(screen)),"Runmap pixels have no clipping or overlap");
        snprintf(path,sizeof(path),"tests/runmap/page-%u.ppm",pages++);save_preview(path);
    }
    fclose(input);printf("%u pages, %u checks, %u failures\n",pages,checks,failures);
    return failures?1:0;
}
