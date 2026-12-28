/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * devourer_sdio — userspace ABI of the SDIO pass-through shim.
 *
 * Linux has no generic userspace interface to an SDIO function (nothing like
 * usbfs or vfio-pci), so this module is the smallest thing that can stand in
 * for one: it claims a function, and forwards CMD52 / CMD53 and the card
 * interrupt to whoever opened its misc device. It knows nothing about the
 * chip behind the function except the one quench write described below.
 *
 * Shared verbatim by the kernel module and src/SdioTransport.cpp.
 */
#ifndef DEVOURER_SDIO_UAPI_H
#define DEVOURER_SDIO_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define DVR_SDIO_ABI_VERSION 1

/* Largest CMD53 payload one ioctl carries. A Realtek RX aggregate is bounded
 * by the 16-bit RX_REQ_LEN register; TX is bounded by the caller. */
#define DVR_SDIO_MAX_XFER (64u * 1024u)

struct dvr_sdio_info {
	__u32 abi_version;
	__u16 vendor;
	__u16 device;
	__u8 func_num;
	__u8 pad[3];
	__u32 cur_blksize;
	__u32 max_blksize;
	__u32 clock_hz;   /* host ios.clock at open time */
	__u32 timing;     /* host ios.timing (MMC_TIMING_*) */
};

/* CMD52: one byte at a 17-bit address. fn 0 addresses the card's CCCR/FBR
 * (the kernel restricts fn-0 writes to the vendor range 0xF0..0xFF). */
struct dvr_sdio_cmd52 {
	__u32 addr;
	__u8 fn;
	__u8 write;
	__u8 val;     /* in for write, out for read */
	__u8 pad;
};

/* CMD53: `len` bytes at `addr` on the claimed function, incrementing address
 * unless DVR_SDIO_F_FIXED. The kernel splits into block + byte transfers
 * exactly as sdio_memcpy_{from,to}io does. */
#define DVR_SDIO_F_WRITE (1u << 0)
#define DVR_SDIO_F_FIXED (1u << 1)
struct dvr_sdio_cmd53 {
	__u32 addr;
	__u32 len;
	__u32 flags;
	__u32 pad;
	__u64 buf;    /* userspace pointer */
};

/* What the interrupt handler writes to stop the card asserting its interrupt
 * line until userspace has serviced it: `len` (1..4) bytes of `val` at
 * `addr`, CMD52 each. The SDIO interrupt is level-triggered and the core
 * re-runs the handler for as long as the card holds it, so a handler that
 * only wakes a waiter would spin; the chip's own interrupt-mask register is
 * the generic way out (Realtek: HIMR = 0). Userspace re-arms by writing the
 * mask back after it has drained the cause. len = 0 detaches the handler. */
struct dvr_sdio_irq_cfg {
	__u32 addr;
	__u8 len;
	__u8 val[4];
	__u8 pad[3];
};

/* Block until the interrupt has fired since the last successful wait, or
 * `timeout_ms` passes. `fired` is 1 or 0; `count` is the running total, so a
 * caller can see coalesced interrupts. */
struct dvr_sdio_irq_wait {
	__u32 timeout_ms;
	__u32 fired;
	__u64 count;
};

#define DVR_SDIO_IOC_MAGIC 'D'
#define DVR_SDIO_IOC_INFO     _IOR(DVR_SDIO_IOC_MAGIC, 1, struct dvr_sdio_info)
#define DVR_SDIO_IOC_CMD52    _IOWR(DVR_SDIO_IOC_MAGIC, 2, struct dvr_sdio_cmd52)
#define DVR_SDIO_IOC_CMD53    _IOW(DVR_SDIO_IOC_MAGIC, 3, struct dvr_sdio_cmd53)
#define DVR_SDIO_IOC_IRQ_CFG  _IOW(DVR_SDIO_IOC_MAGIC, 4, struct dvr_sdio_irq_cfg)
#define DVR_SDIO_IOC_IRQ_WAIT _IOWR(DVR_SDIO_IOC_MAGIC, 5, struct dvr_sdio_irq_wait)
#define DVR_SDIO_IOC_SET_BLKSIZE _IOW(DVR_SDIO_IOC_MAGIC, 6, __u32)

#endif /* DEVOURER_SDIO_UAPI_H */
