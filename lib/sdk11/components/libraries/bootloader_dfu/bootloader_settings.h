/* Copyright (c) 2014 Nordic Semiconductor. All Rights Reserved.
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
 * @defgroup nrf_bootloader_settings Bootloader settings API.
 * @{     
 *  
 * @brief Bootloader settings module interface.
 */
 
#ifndef BOOTLOADER_SETTINGS_H__
#define BOOTLOADER_SETTINGS_H__

#include <stdbool.h>
#include <stdint.h>
#include "bootloader_types.h"

/**@brief Function for getting the bootloader settings.
 * 
 * @param[out] pp_bootloader_settings Bootloader settings. 
 */
void bootloader_util_settings_get(const bootloader_settings_t ** pp_bootloader_settings);

/**@brief Function for marking bank 0 invalid until the settings are saved again.
 *
 * @param[in] app_changed The application may be left incomplete: it is about to change, or a new SoftDevice
 *                        moves its start.
 *
 * @note Writes flash through the NVMC: not while the SoftDevice is enabled.
 */
void bootloader_util_bank_0_invalidate(bool app_changed);

/**@brief Function for checking if the application was left incomplete, so that only a transfer containing
 *        it can make bank 0 valid.
 */
bool bootloader_util_app_is_incomplete(void);

#endif // BOOTLOADER_SETTINGS_H__

/**@} */
