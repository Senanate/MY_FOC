#include "serial.h"
#include "SEGGER_RTT.h"

int fputc(int ch, FILE *f)
{
  (void)f;
  /* Always return ch so printf never latches stdout error when host is disconnected. */
  SEGGER_RTT_PutChar(0, (char)ch);
  return ch;
}
