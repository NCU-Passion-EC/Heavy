/* CubeMX USB CDC 接口的替身：APP 层只用到 communication.h 里的结构体与全局量，
 * 不调用 CDC_Transmit_FS，所以这里留空。 */
#ifndef HEAVY_TEST_USBD_CDC_IF_H
#define HEAVY_TEST_USBD_CDC_IF_H

#include "hal_compat.h"

#endif
