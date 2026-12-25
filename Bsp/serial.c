#include "serial.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include <stdlib.h>

/**
 * @brief  将标准输出 printf 重定向到 SEGGER RTT 上行通道 0
 * @note   始终返回 ch，避免上位机未连接时锁死 stdout 错误标志
 */
int fputc(int ch, FILE *f)
{
  (void)f;
  SEGGER_RTT_PutChar(0, (char)ch);
  return ch;
}

/**
 * @brief  解析单行数值指令字符串（支持纯数字以及 v=/vel=/i=/iq= 前缀）
 * @param  line     以 '\0' 结尾的一行文本
 * @param  max_abs  对称安全限幅上限（> 0 时限幅到 [-max_abs, +max_abs]）
 * @param  val_out  解析成功且限幅后的目标值
 * @retval 1 解析成功；0 空行或非法格式
 */
static uint8_t parse_cmd_line(const char *line, float max_abs, float *val_out)
{
  const char *p          = line;
  uint8_t     has_prefix = 0U;

  /* 跳过行首空白字符 */
  while (*p == ' ' || *p == '\t')
  {
    p++;
  }
  if (*p == '\0')
  {
    return 0U;
  }

  /* 兼容可选前缀：v / V / vel / VEL（转速）或 i / I / iq / IQ（电流） */
  if (*p == 'v' || *p == 'V')
  {
    has_prefix = 1U;
    p++;
    if ((p[0] == 'e' || p[0] == 'E') && (p[1] == 'l' || p[1] == 'L'))
    {
      p += 2;
    }
  }
  else if (*p == 'i' || *p == 'I')
  {
    has_prefix = 1U;
    p++;
    if (*p == 'q' || *p == 'Q')
    {
      p++;
    }
  }

  /* 若匹配到字母前缀，跳过后面可选的空格及 '=' / ':' 分隔符 */
  if (has_prefix)
  {
    while (*p == ' ' || *p == '\t')
    {
      p++;
    }
    if (*p == '=' || *p == ':')
    {
      p++;
    }
    while (*p == ' ' || *p == '\t')
    {
      p++;
    }
  }

  /* 解析浮点数，拒绝空数值、NaN / Inf 以及末尾夹杂非法字符的指令 */
  char  *endptr = NULL;
  float  val    = strtof(p, &endptr);
  if (endptr == p || !isfinite(val))
  {
    return 0U;
  }
  while (*endptr == ' ' || *endptr == '\t')
  {
    endptr++;
  }
  if (*endptr != '\0')
  {
    return 0U;
  }

  /* 安全限幅，防止手误输入过大目标转速或电流导致电机猛冲 */
  if (max_abs > 0.0f)
  {
    if (val >  max_abs) val =  max_abs;
    if (val < -max_abs) val = -max_abs;
  }

  *val_out = val;
  return 1U;
}

/**
 * @brief  非阻塞读取 RTT 下行通道 0 并按行解析目标设定值指令
 * @note   单次调用最多读取 64 字节，保证 1 kHz FOC 控制周期内耗时严格可控；
 *         若一次到达多条指令，以最后一条有效指令为准。
 */
uint8_t rtt_cmd_poll(float *val_out, float max_abs)
{
  static char    s_cmd_buf[RTT_CMD_BUF_SIZE]; /* 跨周期行缓冲，用于拼接分包到达的指令 */
  static uint8_t s_cmd_len      = 0U;         /* 当前行已缓存字节数 */
  static uint8_t s_cmd_overflow = 0U;         /* 超长行丢弃标志，遇到换行符后自动清零 */

  if (val_out == NULL || !SEGGER_RTT_HasData(0U))
  {
    return 0U;
  }

  char     rx_chunk[64];
  unsigned n       = SEGGER_RTT_Read(0U, rx_chunk, sizeof(rx_chunk));
  uint8_t  updated = 0U;

  for (unsigned i = 0U; i < n; i++)
  {
    char ch = rx_chunk[i];

    if (ch == '\r' || ch == '\n')
    {
      /* 遇到回车或换行，触发当前行解析并复位行状态 */
      if (!s_cmd_overflow && s_cmd_len > 0U)
      {
        s_cmd_buf[s_cmd_len] = '\0';
        if (parse_cmd_line(s_cmd_buf, max_abs, val_out))
        {
          updated = 1U;
        }
      }
      s_cmd_len      = 0U;
      s_cmd_overflow = 0U;
    }
    else if (!s_cmd_overflow)
    {
      if (s_cmd_len < (uint8_t)(sizeof(s_cmd_buf) - 1U))
      {
        s_cmd_buf[s_cmd_len++] = ch;
      }
      else
      {
        /* 超长行整行丢弃，避免截断后把残留数字误当成目标指令 */
        s_cmd_overflow = 1U;
      }
    }
  }

  return updated;
}
