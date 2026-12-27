// SPDX-License-Identifier: GPL-2.0
//
// Sends through a USB network card that implements the CDC ECM or CDC NCM class.
// The USB scan in usbhcd.c has already found and configured the card.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "heap.h"
#include "usbhcd.h"

#include "string.h"

#include "netdrv.h"

//------------------------------------------------------------------------------
// Constants
//------------------------------------------------------------------------------

#define BUFFER_SIZE     1024            // per slot: a frame plus the NCM headers, padding and alignment

#define NTH16_SIZE      12              // NCM block header
#define NDP16_SIZE      16              // NCM table with one frame and the end marker

//------------------------------------------------------------------------------
// Private Variables
//------------------------------------------------------------------------------

static uintptr_t        buffers = 0;
static unsigned int     num_queued = 0;
static bool             failed = false;

//------------------------------------------------------------------------------
// Private Functions
//------------------------------------------------------------------------------

static void put16(uint8_t *pos, unsigned int val)
{
    pos[0] = val;
    pos[1] = val >> 8;
}

static int align_up(int offset, int alignment)
{
    return (offset + alignment - 1) / alignment * alignment;
}

// Wraps the frame in a block with 16-bit offsets and without CRC, the format every NCM card starts with.
static int build_ncm_block(uint8_t *block, const void *frame, int length)
{
    int ndp = align_up(NTH16_SIZE, usb_net.ndp_align);
    // The rule is about the start of the payload, 14 bytes into the frame.
    int start = align_up(ndp + NDP16_SIZE, 4);
    while ((start + 14) % usb_net.frame_divisor != usb_net.frame_remainder) start++;

    memset(block, 0, start);
    memcpy(block + start, frame, length);

    memcpy(block, "NCMH", 4);
    put16(block +  4, NTH16_SIZE);
    put16(block +  6, num_queued);              // sequence number
    put16(block + 10, ndp);

    memcpy(block + ndp, "NCM0", 4);
    put16(block + ndp +  4, NDP16_SIZE);
    put16(block + ndp +  8, start);
    put16(block + ndp + 10, length);

    return start + length;
}

//------------------------------------------------------------------------------
// Driver Interface
//------------------------------------------------------------------------------

static bool usb_match(uint16_t vendor_id, uint16_t device_id, uint8_t revision)
{
    (void)vendor_id; (void)device_id; (void)revision;
    return false;                               // not a PCI card
}

static bool usb_init(uint16_t device_id, uintptr_t mmio, uintptr_t dma_page)
{
    (void)device_id; (void)mmio; (void)dma_page;
    if (!usb_net.found) return false;
    buffers = heap_alloc(HEAP_TYPE_LM_1, NETDRV_SLOTS * BUFFER_SIZE, 4096);
    return buffers != 0;
}

static bool usb_link_is_up(void)
{
    return !failed;
}

static bool usb_slot_busy(int slot)
{
    if (failed) return false;
    int pending = usb_net_pending();
    if (pending < 0) {
        failed = true;                          // unplugged, for example: never try again
        return false;
    }
    // The slots are used in turn, so the pending ones are those used last.
    return (int)((num_queued - 1 - slot) % NETDRV_SLOTS) < pending;
}

static void usb_kick(void)
{
}

static bool usb_send(int slot, uintptr_t frame, int length)
{
    if (failed) return false;

    uint8_t *buffer = (uint8_t *)(buffers + slot * BUFFER_SIZE);
    bool ncm = usb_net.subclass == USB_NET_NCM;
    if (ncm) {
        length = build_ncm_block(buffer, (const void *)frame, length);
    } else {
        memcpy(buffer, (const void *)frame, length);
    }
    // A transfer ends with a short packet. Avoid the need for an empty one.
    if (length % usb_net.max_packet_size == 0) buffer[length++] = 0;
    if (ncm) put16(buffer + 8, length);

    if (!usb_net_send(buffer, length)) return false;
    num_queued++;
    return true;
}

static void usb_stop(void)
{
    // The controller only reads from the buffers. It is reset along with the machine.
}

const netdrv_t netdrv_usb = {
    .match      = usb_match,
    .init       = usb_init,
    .link_is_up = usb_link_is_up,
    .slot_busy  = usb_slot_busy,
    .kick       = usb_kick,
    .send       = usb_send,
    .stop       = usb_stop,
};
