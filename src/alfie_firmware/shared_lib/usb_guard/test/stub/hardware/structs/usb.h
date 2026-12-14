#pragma once
#include <stdint.h>
struct usb_hw_t { uint32_t sof_rd; }; extern usb_hw_t g_usb;
#define usb_hw (&g_usb)
#define USB_SOF_RD_BITS 0x7ffu
