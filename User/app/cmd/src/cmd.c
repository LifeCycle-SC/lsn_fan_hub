/********************************** (C) COPYRIGHT *******************************
 * File Name          : cmd.c
 * Description        : 解析 sel=mb / sel=hub
 *******************************************************************************/
#include "cmd.h"
#include "board_mux.h"
#include "fan_in.h"
#include "log.h"
#include "string.h"

#define CMD_LINE_MAX  48

static char s_line[CMD_LINE_MAX];
static uint8_t s_len;

static void cmd_trim_inplace(char *s)
{
    char *p = s;
    char *q;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (p != s) {
        memmove(s, p, strlen(p) + 1);
    }
    q = s + strlen(s);
    while (q > s && (q[-1] == ' ' || q[-1] == '\t' || q[-1] == '\r')) {
        *--q = '\0';
    }
}

static void cmd_handle_line(char *line)
{
    cmd_trim_inplace(line);
    if (line[0] == '\0') {
        return;
    }

    if (strcmp(line, "sel=hub") == 0) {
        board_mux_set_sel(1);
        LOGI("sel=hub rainbow + fan breath");
    } else if (strcmp(line, "sel=mb") == 0) {
        board_mux_set_sel(0);
        LOGI("sel=mb copy MB ARGB + fan PWM");
    } else if (strcmp(line, "fan") == 0) {
        uint8_t ch;
        LOGI("mb_duty=%u", fan_in_get_mb_duty());
        for (ch = 0; ch < FAN_IN_CH_NUM; ch++) {
            LOGI("fan%u stack=%u rpm=%u", ch,
                 fan_in_get_stack(ch), fan_in_get_rpm(ch));
        }
    } else {
        LOGW("unknown cmd:%s", line);
    }
}

void cmd_init(void)
{
    s_len = 0;
    memset(s_line, 0, sizeof(s_line));
}

void cmd_feed_byte(uint8_t ch)
{
    if (ch == '\r') {
        return;
    }
    if (ch == '\n') {
        s_line[s_len] = '\0';
        cmd_handle_line(s_line);
        s_len = 0;
        return;
    }
    if (s_len + 1u < CMD_LINE_MAX) {
        s_line[s_len++] = (char)ch;
    } else {
        s_len = 0;
    }
}
