/*********************************************************************
*                   (c) SEGGER Microcontroller GmbH                  *
*                        The Embedded Experts                        *
*                           www.segger.com                           *
**********************************************************************
*                                                                    *
*        SEGGER RTT * Real Time Transfer for embedded targets        *
*                  https://github.com/SEGGERMicro/RTT                *
*                                                                    *
**********************************************************************

---------------------------END-OF-HEADER------------------------------
Purpose : User configuration file for RTT.
          For available configuration,
          refer to SEGGER_RTT_ConfDefaults.h.

----------------------------------------------------------------------
*/

#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H


/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/
/* 上行缓冲 2 KB：500 Hz（24 B/帧）下可缓存约 170 ms，防止 USB 抖动丢帧 */
#define BUFFER_SIZE_UP                            (2048)

/* 下行缓冲 64 B：默认仅 16 B，适当放大以防上位机连续下发控制命令时截断 */
#define BUFFER_SIZE_DOWN                          (64)

#endif
/*************************** End of file ****************************/
