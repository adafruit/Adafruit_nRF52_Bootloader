/* Copyright (c) 2013 Nordic Semiconductor. All Rights Reserved.
 *
 * The information contained herein is property of Nordic Semiconductor ASA.
 * Terms and conditions of usage are described in detail in NORDIC
 * SEMICONDUCTOR STANDARD SOFTWARE LICENSE AGREEMENT.
 *
 * Licensees are granted free, non-transferable use of the information. NO
 * WARRANTY of ANY KIND is provided. This heading must NOT be removed from
 * the file.
 *
 */
 
/**@file
 *
 * @defgroup nrf_bootloader Bootloader API.
 * @{     
 *
 * @brief Bootloader module interface.
 */

#ifndef BOOTLOADER_H__
#define BOOTLOADER_H__

#include <stdbool.h>
#include <stdint.h>
#include "bootloader_types.h"
#include <dfu_types.h>

/**@brief Function for initializing the Bootloader.
 * 
 * @retval     NRF_SUCCESS If bootloader was succesfully initialized. 
 */
uint32_t bootloader_init(void);

/**@brief Function to check if bootloader must be reentered after a reset
 * @details: This function can only be called after bootloader_dfu_start returns
 * @retval     true          If device must reboot to the bootloader
 * @retval     false         If device must reboot to the application, if possible
 */
bool bootloader_must_reset_to_self(void);

/**@brief Function for validating application region in flash.
 * @retval     true          If Application region is valid.
 * @retval     false         If Application region is not valid.
 */
bool bootloader_app_is_valid(void);

/**@brief Function for starting the Device Firmware Update.
 *
 * @param[in]  ota                   Use BLE OTA instead of serial/USB; the timeout does not apply.
 * @param[in]  timeout_ms            Exit if no update started within this time, 0 for no timeout.
 * @param[in]  cancel_timeout_on_usb USB enumeration cancels the timeout.
 * @param[in]  vbus_extend_ms        Added once to timeout_ms if VBUS is present when it expires; unused without USB.
 *
 * @retval     NRF_SUCCESS If new application image was successfully transferred.
 */
uint32_t bootloader_dfu_start(bool ota, uint32_t timeout_ms, bool cancel_timeout_on_usb, uint32_t vbus_extend_ms);

/**@brief Function for exiting bootloader and booting into application.
 *
 * @details This function will disable SoftDevice and all interrupts before jumping to application.
 *          The SoftDevice vector table base for interrupt forwarding will be set the application
 *          address.
 *
 * @param[in]  app_addr      Address to the region where the application is stored.
 */
void bootloader_app_start(void);

/**@brief Function for retrieving the bootloader settings.
 *
 * @param[out] p_settings    A copy of the current bootloader settings is returned in the structure
 *                           provided.
 */
void bootloader_settings_get(bootloader_settings_t * const p_settings);

/**@brief Function for processing DFU status update.
 *
 * @param[in]  update_status DFU update status.
 */
void bootloader_dfu_update_process(dfu_update_status_t update_status);

/**@brief Mark that startup DFU has received valid update activity.
 *
 * @details This suppresses the startup timeout or USB unplug fallback that is only
 *          meant for the "entered bootloader, but never started an update" case.
 */
void bootloader_dfu_activity_mark(void);

/**@brief Mark that the USB DFU session was enumerated by a host.
 *
 * @details Called from tud_mount_cb(). Enables the USB-unplug exit path in
 *          wait_for_events(), which exits startup DFU once VBUS is removed.
 */
void bootloader_mark_usb_mounted(void);

/**@brief Function getting state of SoftDevice update in progress.
 *        After a successfull SoftDevice transfer the system restarts in orderto disable SoftDevice
 *        and complete the update.
 *
 * @retval     true          A SoftDevice update is in progress. This indicates that second stage 
 *                           of a SoftDevice update procedure can be initiated.
 * @retval     false         No SoftDevice update is in progress.
 */
bool bootloader_dfu_sd_in_progress(void);

/**@brief Function for continuing the Device Firmware Update of a SoftDevice.
 * 
 * @retval     NRF_SUCCESS If the final stage of SoftDevice update was successful. 
 */
uint32_t bootloader_dfu_sd_update_continue(void);

/**@brief Function for finalizing the Device Firmware Update of a SoftDevice.
 * 
 * @retval     NRF_SUCCESS If the final stage of SoftDevice update was successful. 
 */
uint32_t bootloader_dfu_sd_update_finalize(void);


void bootloader_mbr_addrs_populate(void);

extern uint32_t proc_soc(void);

#endif // BOOTLOADER_H__

/**@} */
