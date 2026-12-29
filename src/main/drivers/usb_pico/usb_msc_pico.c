/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#ifdef USE_USB_MSC

#include <string.h>

#include "build/build_config.h"

#include "common/maths.h"
#include "common/utils.h"

#include "blackbox/blackbox.h"

#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/usb_msc.h"
#include "drivers/usb_pico/usb_cdc.h"

// Storage backends (SD SPI / EMFAT) use the legacy USBD storage fops interface.
// On PICO we include the lightweight header with the callback struct.
#include "usbd_msc_mem.h"

// Backends provided by common MSC storage layers
#ifdef USE_SDCARD_SPI
// Provide an internal SPI SD backend for PICO builds so we don't rely on
// non-PICO storage sources being compiled in.
#include "drivers/sdcard.h"
#include "pg/sdcard.h"
static int8_t pico_sdspi_Init(uint8_t lun)
{
    UNUSED(lun);
    sdcard_init(sdcardConfig());
    return 0;
}
static int8_t pico_sdspi_GetCapacity(uint8_t lun, uint32_t *block_num, uint32_t *block_size)
{
    UNUSED(lun);
    *block_num = sdcard_getMetadata()->numBlocks;
    *block_size = 512;
    return 0;
}
static int8_t pico_sdspi_IsReady(uint8_t lun)
{
    UNUSED(lun);
    return sdcard_poll() ? 0 : -1;
}
static int8_t pico_sdspi_IsWriteProtected(uint8_t lun)
{
    UNUSED(lun);
    return 0;
}
// Longest one block may take before the host is told the operation failed, instead of the device hanging. Longer
// than the SD driver's own write timeout, so a card that is merely slow is waited for.
#define PICO_SDSPI_OP_TIMEOUT_MS 3000

static volatile bool pico_sdspi_opDone;
static volatile bool pico_sdspi_opFailed;

static void pico_sdspi_opComplete(sdcardBlockOperation_e operation, uint32_t blockIndex, uint8_t *buffer, uint32_t callbackData)
{
    UNUSED(operation);
    UNUSED(blockIndex);
    UNUSED(callbackData);

    // The driver passes a NULL buffer when the operation failed
    pico_sdspi_opFailed = buffer == NULL;
    pico_sdspi_opDone = true;
}

// Whether an operation started at startMs has to be given up: it ran out of time, or the card was reset meanwhile
// (a reset loses whatever was being written, even if the card comes back) or stopped responding altogether.
static bool pico_sdspi_opAbandoned(timeMs_t startMs)
{
    return !sdcard_isInitialized() || millis() - startMs > PICO_SDSPI_OP_TIMEOUT_MS;
}

// Poll the card until it takes the next operation. False if the operation has to be given up.
static bool pico_sdspi_waitReady(timeMs_t startMs)
{
    while (!sdcard_poll()) {
        if (pico_sdspi_opAbandoned(startMs)) {
            return false;
        }
    }

    return true;
}

// Poll the card until the pending operation's callback. False if the operation failed or has to be given up.
static bool pico_sdspi_waitDone(timeMs_t startMs)
{
    while (!pico_sdspi_opDone) {
        sdcard_poll();
        if (!pico_sdspi_opDone && pico_sdspi_opAbandoned(startMs)) {
            return false;
        }
    }

    return !pico_sdspi_opFailed;
}

static int8_t pico_sdspi_Read(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_count)
{
    UNUSED(lun);
    for (uint16_t i = 0; i < blk_count; i++) {
        const timeMs_t startMs = millis();

        pico_sdspi_opDone = false;
        while (!sdcard_readBlock(blk_addr + i, buf + (512u * i), pico_sdspi_opComplete, 0)) {
            if (!pico_sdspi_waitReady(startMs)) {
                return -1;
            }
        }
        if (!pico_sdspi_waitDone(startMs)) {
            return -1;
        }
    }
    mscSetActive();
    return 0;
}
static int8_t pico_sdspi_Write(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_count)
{
    UNUSED(lun);
    for (uint16_t i = 0; i < blk_count; i++) {
        const timeMs_t startMs = millis();
        sdcardOperationStatus_e status;

        pico_sdspi_opDone = false;
        while ((status = sdcard_writeBlock(blk_addr + i, buf + (512u * i), pico_sdspi_opComplete, 0)) == SDCARD_OPERATION_BUSY) {
            if (!pico_sdspi_waitReady(startMs)) {
                return -1;
            }
        }
        if (status == SDCARD_OPERATION_FAILURE) {
            return -1;
        }
        // The callback comes once the block is sent; the card then stays busy until it has stored it
        if ((status == SDCARD_OPERATION_IN_PROGRESS && !pico_sdspi_waitDone(startMs)) || !pico_sdspi_waitReady(startMs)) {
            return -1;
        }
    }
    mscSetActive();
    return 0;
}
static int8_t pico_sdspi_GetMaxLun(void)
{
    return 0;
}
static uint8_t pico_sdspi_Inquirydata[] = {
    0x00, 0x80, 0x02, 0x02,
    (USBD_STD_INQUIRY_LENGTH - 5),
    0x00, 0x00, 0x00,
    'W','I','N','G','F','L','T',' ',                                 // vendor: 8 bytes
    'S','D',' ','S','t','o','r','a','g','e',' ',' ',' ',' ',' ',' ', // product: 16 bytes (was 15 - short one byte, which shifted the revision and read one byte past the array)
    '0','.','0','1'                                                  // revision: 4 bytes
};
STATIC_ASSERT(sizeof(pico_sdspi_Inquirydata) == USBD_STD_INQUIRY_LENGTH, pico_sdspi_inquiry_must_be_36_bytes);
USBD_STORAGE_cb_TypeDef USBD_MSC_MICRO_SD_SPI_fops = {
    pico_sdspi_Init,
    pico_sdspi_GetCapacity,
    pico_sdspi_IsReady,
    pico_sdspi_IsWriteProtected,
    pico_sdspi_Read,
    pico_sdspi_Write,
    pico_sdspi_GetMaxLun,
    (int8_t *)pico_sdspi_Inquirydata,
};
#endif
#ifdef USE_FLASHFS
extern USBD_STORAGE_cb_TypeDef USBD_MSC_EMFAT_fops;
#endif

#include "tusb_config.h"

// TinyUSB device API
#define _STDIO_H_
#include "tusb.h"

// CDC is initialized in usb_cdc.c which also initializes TinyUSB core.
// Here we only ensure TinyUSB is up and register MSC callbacks via TinyUSB.

// TinyUSB MSC callbacks - forward to existing USBD_STORAGE_fops for SD/FLASH

bool pico_msc_active = false;

// Selected storage backend (registered in mscStart)
static USBD_STORAGE_cb_TypeDef *msc_storage = NULL;

#define MSC_SD_INIT_TIMEOUT 2000

static int8_t storage_get_capacity(uint8_t lun, uint32_t *block_count, uint32_t *block_size)
{
    if (!msc_storage) {
        return -1;
    }
    return msc_storage->GetCapacity(lun, block_count, block_size);
}

// TinyUSB does not check the address the host asks for
static bool storage_in_range(uint8_t lun, uint32_t lba, uint32_t bufsize)
{
    uint32_t count, size;
    const uint32_t blocks = (bufsize + 511u) / 512u;

    return storage_get_capacity(lun, &count, &size) == 0 && lba < count && blocks <= count - lba;
}

// TinyUSB: Called when received SCSI READ10/WRITE10 command.
int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize)
{
    if (!msc_storage || !storage_in_range(lun, lba, bufsize)) {
        return -1;
    }
    // offset is always 0 for 512-byte block alignment, but handle generically
    uint8_t *buf = (uint8_t *)buffer;
    if (offset == 0 && (bufsize % 512u) == 0) {
        uint16_t block_len = (uint16_t)(bufsize / 512u);
        if (msc_storage->Read(lun, buf, lba, block_len) != 0) {
            return -1;
        }
        mscSetActive();
        return (int32_t)bufsize;
    }
    // Fallback: read one block then memcpy slice
    uint8_t temp[512];
    if (msc_storage->Read(lun, temp, lba, 1) != 0) {
        return -1;
    }
    const uint32_t n = MIN(bufsize, 512u - offset);
    memcpy(buf, temp + offset, n);
    mscSetActive();
    return (int32_t)n;
}

bool tud_msc_is_writable_cb(uint8_t lun)
{
    if (!msc_storage) {
        return false;
    }
    return msc_storage->IsWriteProtected(lun) == 0;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize)
{
    if (!msc_storage || !storage_in_range(lun, lba, bufsize)) {
        return -1;
    }
    if (msc_storage->IsWriteProtected(lun) != 0) {
        return -1;
    }
    if (offset == 0 && (bufsize % 512u) == 0) {
        uint16_t block_len = (uint16_t)(bufsize / 512u);
        if (msc_storage->Write(lun, (uint8_t *)buffer, lba, block_len) != 0) {
            return -1;
        }
        mscSetActive();
        return (int32_t)bufsize;
    }
    // Fallback: read-modify-write block
    uint8_t temp[512];
    if (msc_storage->Read(lun, temp, lba, 1) != 0) {
        return -1;
    }
    const uint32_t n = MIN(bufsize, 512u - offset);
    memcpy(temp + offset, buffer, n);
    if (msc_storage->Write(lun, temp, lba, 1) != 0) {
        return -1;
    }
    mscSetActive();
    return (int32_t)n;
}

// Invoked to determine disk size
void tud_msc_capacity_cb(uint8_t lun, uint32_t *block_count, uint16_t *block_size)
{
    uint32_t count = 0;
    uint32_t size32 = 512;
    if (storage_get_capacity(lun, &count, &size32) == 0) {
        *block_count = count;
        *block_size = (uint16_t)size32;
    } else {
        *block_count = 0;
        *block_size = 512;
    }
}

// Invoked to check if device is ready for read/write
bool tud_msc_test_unit_ready_cb(uint8_t lun)
{
    if (!msc_storage) {
        return false;
    }
    return msc_storage->IsReady(lun) == 0;
}

// SCSI INQUIRY
void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4])
{
    UNUSED(lun);

    if (msc_storage && msc_storage->pInquiry) {
        // Map from standard 36-byte inquiry to TinyUSB split fields
        memcpy(vendor_id, &msc_storage->pInquiry[8], 8);
        memcpy(product_id, &msc_storage->pInquiry[16], 16);
        memcpy(product_rev, &msc_storage->pInquiry[32], 4);
        return;
    }
    const char vid[8] = { 'B','e','t','a','F','l','t',' ' };
    const char pid[16] = { 'M','S','C',' ','S','t','o','r','a','g','e',' ',' ',' ',' ',' ' };
    const char rev[4] = { '0','.','0','1' };
    memcpy(vendor_id, vid, 8);
    memcpy(product_id, pid, 16);
    memcpy(product_rev, rev, 4);
}

// SCSI REQUEST SENSE, leave default if not needed
bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject)
{
    UNUSED(lun); UNUSED(power_condition); UNUSED(start); UNUSED(load_eject);
    return true;
}

// Handle other SCSI commands not handled by simple callbacks above
int32_t tud_msc_scsi_cb(uint8_t lun, const uint8_t scsi_cmd[16], void* buffer, uint16_t bufsize)
{
    UNUSED(lun);
    UNUSED(scsi_cmd);
    UNUSED(buffer);
    UNUSED(bufsize);
    // Return -1 to indicate unsupported command
    return -1;
}

uint8_t mscStart(void)
{
    msc_storage = NULL;

    // Decide backend based on configuration
    switch (blackboxConfig()->device) {
#ifdef USE_SDCARD
    case BLACKBOX_DEVICE_SDCARD:
        #ifdef USE_SDCARD_SPI
        msc_storage = &USBD_MSC_MICRO_SD_SPI_fops;
        #endif
        if (!msc_storage) {
            return 1;
        }
        if (msc_storage->Init) {
            msc_storage->Init(0);
        }
        {
            // Wingflight has no cmpTimeMs() (upstream-Betaflight-only helper);
            // plain unsigned wrap-safe subtraction is equivalent here.
            const uint32_t start = millis();
            while (msc_storage->IsReady && msc_storage->IsReady(0) != 0) {
                if (millis() - start > MSC_SD_INIT_TIMEOUT) {
                    return 1; // error
                }
            }
        }
        break;
#endif

#ifdef USE_FLASHFS
    case BLACKBOX_DEVICE_FLASH:
        msc_storage = &USBD_MSC_EMFAT_fops;
        if (msc_storage->Init) {
            msc_storage->Init(0);
        }
        break;
#endif
    default:
        return 1;
    }

    // Must be set BEFORE the device stack can serve a GET_DESCRIPTOR -
    // tud_descriptor_configuration_cb() (usb_descriptors.c) selects the
    // MSC-only configuration from this flag.
    pico_msc_active = true;

    if (!tud_inited()) {
        tusb_init();
    } else {
        // TinyUSB (and likely the host's view of us as a CDC device) is
        // already up: force a re-enumeration so the host re-reads the
        // configuration descriptor and sees MSC instead of CDC. Without
        // this the descriptor callback is simply never asked again and MSC
        // mode silently never appears.
        tud_disconnect();
        delay(50);
        tud_connect();
    }

    return 0;
}

void mscTask(void)
{
    // Once the VCP is up, usb_cdc.c's worker IRQ also pumps the stack, so go
    // through its mutex: tud_task() is not re-entrant, and a nested call arms
    // the same endpoint twice ("ep %02X was already available" panic).
    if (cdc_usb_configured()) {
        cdc_usb_background_task();
    } else {
        tud_task();
    }
}
#endif // USE_USB_MSC


