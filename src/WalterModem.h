/**
 * @file WalterModem.h
 * @author Daan Pape <daan@dptechnics.com>
 * @author Arnoud Devoogdt <arnoud@dptechnics.com>
 * @date 8 October 2026
 * @version 1.6.1
 * @copyright DPTechnics bv <info@dptechnics.com>
 * @brief Walter Modem library
 *
 * @section LICENSE
 *
 * Copyright (C) 2026, DPTechnics bv
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted
 * provided that the following conditions are met:
 *
 *   1. Redistributions of source code must retain the above copyright notice, this list of
 *      conditions and the following disclaimer.
 *
 *   2. Redistributions in binary form must reproduce the above copyright notice, this list of
 *      conditions and the following disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *
 *   3. Neither the name of DPTechnics bv nor the names of its contributors may be used to endorse
 *      or promote products derived from this software without specific prior written permission.
 *
 *   4. This software, with or without modification, must only be used with a Walter board from
 *      DPTechnics bv.
 *
 *   5. Any software provided in binary form under this license must not be reverse engineered,
 *      decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY DPTECHNICS BV “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, NONINFRINGEMENT, AND
 * FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL DPTECHNICS BV OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * @section DESCRIPTION
 *
 * This file contains the headers of Walter's modem library.
 */

#ifndef WALTER_MODEM_H
#define WALTER_MODEM_H

#include <bitset>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <mutex>

#ifdef ARDUINO

#undef ARDUINO_SERIAL_EVENT_TASK_STACK_SIZE
#define ARDUINO_SERIAL_EVENT_TASK_STACK_SIZE 4096
#undef CONFIG_ARDUINO_SERIAL_EVENT_TASK_STACK_SIZE
#define CONFIG_ARDUINO_SERIAL_EVENT_TASK_STACK_SIZE 4096
#include <Arduino.h>

#else

#include "sdkconfig.h"
#ifndef CONFIG_WALTER_MODEM_KCONFIG
#warning "It is highly recommended to use KConfig and the idf.py menuconfig when using ESP-IDF \
for efficient configuration management."
#endif

#endif

#ifndef DISABLE_USED_WARNING
#define DISABLE_USED_WARNING __attribute__((unused))
#endif

#ifdef CONFIG_WALTER_MODEM_KCONFIG

#define CONFIG(name, type, default_value) static constexpr type name = CONFIG_##name;

#else

#define CONFIG(name, type, default_value) inline static constexpr type name = default_value;

/* configuration defaults for arduino or when KCONFIG is disabled */
#ifndef CONFIG_WALTER_MODEM_ENABLE_SOCKETS
#define CONFIG_WALTER_MODEM_ENABLE_SOCKETS 1
#endif
#ifndef CONFIG_WALTER_MODEM_ENABLE_MQTT
#define CONFIG_WALTER_MODEM_ENABLE_MQTT 1
#endif
#ifndef CONFIG_WALTER_MODEM_ENABLE_GNSS
#define CONFIG_WALTER_MODEM_ENABLE_GNSS 1
#endif
#ifndef CONFIG_WALTER_MODEM_ENABLE_HTTP
#define CONFIG_WALTER_MODEM_ENABLE_HTTP 1
#endif
#ifndef CONFIG_WALTER_MODEM_ENABLE_COAP
#define CONFIG_WALTER_MODEM_ENABLE_COAP 1
#endif
#ifndef CONFIG_BLUECHERRY_ENABLE
#define CONFIG_BLUECHERRY_ENABLE 1
#endif
#ifndef CONFIG_WALTER_MODEM_ENABLE_MOTA
#define CONFIG_WALTER_MODEM_ENABLE_MOTA 1
#endif

#endif

#if CONFIG_BLUECHERRY_ENABLE && !CONFIG_WALTER_MODEM_ENABLE_MOTA
#error Bluecherry cannot be enabled with OTA or MOTA disabled.
#endif

#if CONFIG_BLUECHERRY_ENABLE && !CONFIG_WALTER_MODEM_ENABLE_SOCKETS
#error Bluecherry cannot be enabled with sockets disabled. Please enable sockets in the configuration.
#endif

#define CONFIG_INT(name, default_value) CONFIG(name, const int, default_value)
#define CONFIG_UINT8(name, default_value) CONFIG(name, const uint8_t, default_value)
#define CONFIG_UINT16(name, default_value) CONFIG(name, const uint16_t, default_value)
#define CONFIG_UINT32(name, default_value) CONFIG(name, const uint32_t, default_value)
#define CONFIG_UINT64(name, default_value) CONFIG(name, const uint64_t, default_value)
#define CONFIG_INT8(name, default_value) CONFIG(name, const int8_t, default_value)
#define CONFIG_INT16(name, default_value) CONFIG(name, const int16_t, default_value)
#define CONFIG_INT32(name, default_value) CONFIG(name, const int32_t, default_value)
#define CONFIG_INT64(name, default_value) CONFIG(name, const int64_t, default_value)

#pragma region KCONFIG

/**
 * @brief The default milliseconds to wait for the modem's reply, per attempt, for every command
 * without a slower default below. Each method also takes timeout_ms.
 */
CONFIG_INT(WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS, 3000)

/**
 * @brief The default timeout_ms of reset() and softReset(), which wait for the modem to boot.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_BOOT_TIMEOUT_MS, 30000)

/**
 * @brief The default timeout_ms of setOpState() (AT+CFUN).
 */
CONFIG_UINT32(WALTER_MODEM_CMD_CFUN_TIMEOUT_MS, 30000)

/**
 * @brief The default timeout_ms of setNetworkSelectionMode() (AT+COPS), which waits for the
 * network.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_COPS_TIMEOUT_MS, 190000)

/**
 * @brief The default timeout_ms of setNetworkAttachmentState() (AT+CGATT), which waits for the
 * network.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_CGATT_TIMEOUT_MS, 150000)

/**
 * @brief The default timeout_ms of setPDPContextActive() (AT+CGACT), which waits for the network.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_CGACT_TIMEOUT_MS, 160000)

/**
 * @brief The default timeout_ms of socketDial() (AT+SQNSD). It covers the longest connection
 * timeout the modem accepts.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_SOCKET_DIAL_TIMEOUT_MS, 130000)

/**
 * @brief The default timeout_ms of socketClose() (AT+SQNSH).
 */
CONFIG_UINT32(WALTER_MODEM_CMD_SOCKET_CLOSE_TIMEOUT_MS, 15000)

/**
 * @brief The default timeout_ms of httpConnect(), which waits until the connection is set up.
 */
CONFIG_UINT32(WALTER_MODEM_CMD_HTTP_CONNECT_TIMEOUT_MS, 130000)

/**
 * @brief The default timeout_ms of coapCreateContext() (AT+SQNCOAPCREATE).
 */
CONFIG_UINT32(WALTER_MODEM_CMD_COAP_CREATE_TIMEOUT_MS, 130000)

/**
 * @brief The default timeout_ms of tlsWriteCredential() (AT+SQNSNVW).
 */
CONFIG_UINT32(WALTER_MODEM_CMD_NVM_WRITE_TIMEOUT_MS, 15000)

/**
 * @brief The default timeout_ms of unlockSIM() (AT+CPIN).
 */
CONFIG_UINT32(WALTER_MODEM_CMD_SIM_TIMEOUT_MS, 10000)

/**
 * @brief The maximum number of items in the CMD queue.
 */
CONFIG_UINT8(WALTER_MODEM_CMD_QUEUE_MAX_ITEMS, 8)

/**
 * @brief The size of the stack of the command and response processing task.
 */
CONFIG_INT(WALTER_MODEM_CMD_TASK_STACK_SIZE, 4096)

/**
 * @brief The size of the stack of the event processing task.
 */
CONFIG_INT(WALTER_MODEM_EVENT_TASK_STACK_SIZE, 8192)

/**
 * @brief The default number of attempts to execute a command.
 */
CONFIG_UINT8(WALTER_MODEM_DEFAULT_CMD_ATTEMPTS, 3)

/**
 * @brief The number of AT buffers in the buffer pool, each WALTER_MODEM_AT_BUFFER_SIZE bytes.
 */
CONFIG_UINT8(WALTER_MODEM_BUFFER_POOL_SIZE, 8)

/**
 * @brief The size of an AT buffer, which holds one received AT line or URC, or one formatted AT
 * command. Received payloads are written straight into the caller's buffer and do not count
 * towards it. The default fits the GNSS fix report, the longest line the modem sends.
 */
CONFIG_UINT16(WALTER_MODEM_AT_BUFFER_SIZE, 1500)

/**
 * @brief The maximum numbers of characters of the APN.
 */
CONFIG_UINT8(WALTER_MODEM_APN_MAX_SIZE, 99)

/**
 * @brief The maximum number of characters in the string representation of the PDP address.
 */
CONFIG_UINT8(WALTER_MODEM_PDP_ADDR_MAX_SIZE, 63)

/**
 * @brief The maximum number of characters of a PDP context username.
 */
CONFIG_UINT8(WALTER_MODEM_PDP_AUTH_USER_MAX_SIZE, 63)

/**
 * @brief The maximum number of characters of a PDP context password.
 */
CONFIG_UINT8(WALTER_MODEM_PDP_AUTH_PASS_MAX_SIZE, 63)

/**
 * @brief The maximum number of PDP contexts that the library can support.
 */
CONFIG_UINT8(WALTER_MODEM_MAX_PDP_CTXTS, 8)

#if CONFIG_WALTER_MODEM_ENABLE_COAP

/**
 * @brief The maximum number of CoAP profiles that the library can support.
 */
CONFIG_UINT8(WALTER_MODEM_MAX_COAP_PROFILES, 3)

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

/**
 * @brief The maximum number of HTTP profiles that the library can support.
 */
CONFIG_UINT8(WALTER_MODEM_MAX_HTTP_PROFILES, 3)

#endif

/**
 * @brief The maximum number of TLS profiles that the library can support.
 */
CONFIG_UINT8(WALTER_MODEM_MAX_TLS_PROFILES, 6)

#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

/**
 * @brief The maximum number of sockets.
 */
CONFIG_UINT8(WALTER_MODEM_MAX_SOCKETS, 6)

#endif

/**
 * @brief The maximum number of URCS the URC queue will retain.
 */
CONFIG_UINT8(WALTER_MODEM_EVENT_QUEUE_MAX_ITEMS, 8)

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

/**
 * @brief The maximum number of tracked GNSS satellites.
 */
CONFIG_UINT8(WALTER_MODEM_GNSS_MAX_SATS, 32)

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief The recommended minimum for the mqtt keep alive time
 */
CONFIG_UINT8(WALTER_MODEM_MQTT_MIN_PREF_KEEP_ALIVE, 20)

/**
 * @brief The maximum allowed mqtt topics to subscribe to.
 */
CONFIG_UINT8(WALTER_MODEM_MQTT_MAX_TOPICS, 4)

#endif
#pragma endregion // KCONFIG
#pragma region CONFIG

/**
 * @brief The size in bytes of the task queue.
 */
#define WALTER_MODEM_CMD_QUEUE_SIZE                                                                \
  WALTER_MODEM_CMD_QUEUE_MAX_ITEMS * sizeof(walter_modem_cmd_queue_t)

/**
 * @brief The maximum number of elements allowed to build an AT command.
 */
#define WALTER_MODEM_COMMAND_MAX_ELEMS 63

/**
 * @brief The size of an APN buffer.
 */
#define WALTER_MODEM_APN_BUF_SIZE (WALTER_MODEM_APN_MAX_SIZE + 1)

/**
 * @brief The size of a PDP address buffer.
 */
#define WALTER_MODEM_PDP_ADDR_BUF_SIZE (WALTER_MODEM_PDP_ADDR_MAX_SIZE + 1)

/**
 * @brief The size of a PDP context username buffer.
 */
#define WALTER_MODEM_PDP_AUTH_USER_BUF_SIZE (WALTER_MODEM_PDP_AUTH_USER_MAX_SIZE + 1)

/**
 * @brief The size of a PDP context password buffer.
 */
#define WALTER_MODEM_PDP_AUTH_PASS_BUF_SIZE (WALTER_MODEM_PDP_AUTH_PASS_MAX_SIZE + 1)

/**
 * @brief The size of the event queue.
 */
#define WALTER_MODEM_EVENT_QUEUE_SIZE WALTER_MODEM_EVENT_QUEUE_MAX_ITEMS * sizeof(WalterModemEvent)

/**
 * @brief The maximum number of characters of an operator name.
 */
#define WALTER_MODEM_OPERATOR_MAX_SIZE 16

/**
 * @brief The size of an operator name buffer.
 */
#define WALTER_MODEM_OPERATOR_BUF_SIZE (WALTER_MODEM_OPERATOR_MAX_SIZE + 1)

/**
 * @brief The maximum number of band selection configurations
 */
#define WALTER_MODEM_MAX_BANDSEL_SETSIZE 32

/**
 * @brief The maximum number of characters in a hostname.
 */
#define WALTER_MODEM_HOSTNAME_MAX_SIZE 127

/**
 * @brief The size of a hostname buffer.
 */
#define WALTER_MODEM_HOSTNAME_BUF_SIZE (WALTER_MODEM_HOSTNAME_MAX_SIZE + 1)

#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief The maximum number of characters in an MQTT topic.
 */
#define WALTER_MODEM_MQTT_TOPIC_MAX_SIZE 127

/**
 * @brief The size of an MQTT topic buffer
 */
#define WALTER_MODEM_MQTT_TOPIC_BUF_SIZE (WALTER_MODEM_MQTT_TOPIC_MAX_SIZE + 1)

#endif
/**
 * @brief SPI flash sectors per erase block, usually large erase block is 32k/64k.
 */
#define SPI_SECTORS_PER_BLOCK 16

/**
 * @brief SPI flash erase block size
 */
#define SPI_FLASH_BLOCK_SIZE (SPI_SECTORS_PER_BLOCK * SPI_FLASH_SEC_SIZE)

/**
 * @brief Encrypted block size within flash.
 */
#define ENCRYPTED_BLOCK_SIZE 16

#pragma endregion // CONFIG

/**
 * @brief Get the character '0' or '1' at offset n in a byte.
 */
#define BITCHAR(x, n) (((x) >> (n)) & 1 ? '1' : '0')

/**
 * @brief Compound literal which represents a byte as a 0-terminated bitstring.
 */
#define BINBYTESTR(x)                                                                              \
  (char[9]) { BITCHAR(x, 7), BITCHAR(x, 6), BITCHAR(x, 5), BITCHAR(x, 4), BITCHAR(x, 3),           \
              BITCHAR(x, 2), BITCHAR(x, 1), BITCHAR(x, 0), '\0' }

#pragma region STP_CONSTANTS

/**
 * @brief The Sequans STP protocol signature request.
 */
#define WALTER_MODEM_STP_SIGNATURE_REQUEST 0x66617374

/**
 * @brief The Sequans STP protocol signature response.
 */
#define WALTER_MODEM_STP_SIGNATURE_RESPONSE 0x74736166

/**
 * @brief The Sequans STP reset operation command.
 */
#define WALTER_MODEM_STP_OPERATION_RESET 0x00

/**
 * @brief The Sequans STP open session command.
 */
#define WALTER_MODEM_STP_OPERATION_OPEN_SESSION 0x01

/**
 * @brief The Sequans STP block transfer command.
 */
#define WALTER_MODEM_STP_OPERATION_TRANSFER_BLOCK_COMMAND 0x02

/**
 * @brief The Sequans STP write block command.
 */
#define WALTER_MODEM_STP_OPERATION_TRANSFER_BLOCK 0x03

#pragma endregion

#include <condition_variable>

#if CONFIG_WALTER_MODEM_ENABLE_MOTA || CONFIG_BLUECHERRY_ENABLE

#include <esp_partition.h>
#include <esp_vfs.h>
#include <esp_vfs_fat.h>
#include <spi_flash_mmap.h>

#endif

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>

#pragma region ENUMS

/**
 * @brief This enum groups status codes of functions and operational components of the modem.
 */
typedef enum {
  WALTER_MODEM_STATE_OK = 0,
  WALTER_MODEM_STATE_ERROR,
  WALTER_MODEM_STATE_TIMEOUT,
  WALTER_MODEM_STATE_NO_MEMORY,
  WALTER_MODEM_STATE_NO_FREE_PDP_CONTEXT,
  WALTER_MODEM_STATE_NO_SUCH_PDP_CONTEXT,
  WALTER_MODEM_STATE_NO_FREE_SOCKET,
  WALTER_MODEM_STATE_NO_SUCH_SOCKET,
  WALTER_MODEM_STATE_NO_SUCH_PROFILE,
  WALTER_MODEM_STATE_BUSY,
  WALTER_MODEM_STATE_NO_DATA
} WalterModemState;

/**
 * @brief The possible states that the SIM card can be in.
 */
typedef enum {
  WALTER_MODEM_SIM_STATE_READY,
  WALTER_MODEM_SIM_STATE_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_PUK_REQUIRED,
  WALTER_MODEM_SIM_STATE_PHONE_TO_SIM_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_PHONE_TO_FIRST_SIM_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_PHONE_TO_FIRST_SIM_PUK_REQUIRED,
  WALTER_MODEM_SIM_STATE_PIN2_REQUIRED,
  WALTER_MODEM_SIM_STATE_PUK2_REQUIRED,
  WALTER_MODEM_SIM_STATE_NETWORK_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_NETWORK_PUK_REQUIRED,
  WALTER_MODEM_SIM_STATE_NETWORK_SUBSET_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_NETWORK_SUBSET_PUK_REQUIRED,
  WALTER_MODEM_SIM_STATE_SERVICE_PROVIDER_PIN_REQUIRED,
  WALTER_MODEM_SIM_STATE_SERVICE_PROVIDER_PUK_REQUIRED,
  WALTER_MODEM_SIM_STATE_CORPORATE_SIM_REQUIRED,
  WALTER_MODEM_SIM_STATE_CORPORATE_PUK_REQUIRED,
} WalterModemSIMState;

/**
 * @brief The different types of 3GPP access technologies supported by Walter.
 */
typedef enum {
  WALTER_MODEM_RAT_LTEM = 0,
  WALTER_MODEM_RAT_NBIOT = 1,
  WALTER_MODEM_RAT_AUTO = 2,
  WALTER_MODEM_RAT_UNKNOWN = 99
} WalterModemRAT;

/**
 * @brief The different operational modes of the modem.
 */
typedef enum {
  WALTER_MODEM_OPSTATE_MINIMUM = 0,
  WALTER_MODEM_OPSTATE_FULL = 1,
  WALTER_MODEM_OPSTATE_NO_RF = 4,
  WALTER_MODEM_OPSTATE_MANUFACTURING = 5,
} WalterModemOpState;

/**
 * @brief The different network registration states that the modem can be in.
 */
typedef enum {
  WALTER_MODEM_NETWORK_REG_NOT_SEARCHING = 0,
  WALTER_MODEM_NETWORK_REG_REGISTERED_HOME = 1,
  WALTER_MODEM_NETWORK_REG_SEARCHING = 2,
  WALTER_MODEM_NETWORK_REG_DENIED = 3,
  WALTER_MODEM_NETWORK_REG_UNKNOWN = 4,
  WALTER_MODEM_NETWORK_REG_REGISTERED_ROAMING = 5,
  WALTER_MODEM_NETWORK_REG_REGISTERED_SMS_ONLY_HOME = 6,
  WALTER_MODEM_NETWORK_REG_REGISTERED_SMS_ONLY_ROAMING = 7,
  WALTER_MODEM_NETWORK_REG_ATTACHED_EMERGENCY_ONLY = 8,
  WALTER_MODEM_NETWORK_REG_REGISTERED_CSFB_NOT_PREFERRED_HOME = 9,
  WALTER_MODEM_NETWORK_REG_REGISTERED_CSFB_NOT_PREFERRED_ROAMING = 10,
  WALTER_MODEM_NETWORK_REG_REGISTERED_TEMP_CONN_LOSS = 80
} WalterModemNetworkRegState;

/**
 * @brief The CME error reporting methods.
 */
typedef enum {
  WALTER_MODEM_CME_ERROR_REPORTS_OFF,
  WALTER_MODEM_CME_ERROR_REPORTS_NUMERIC,
  WALTER_MODEM_CME_ERROR_REPORTS_VERBOSE
} WalterModemCMEErrorReportsType;

/**
 * @brief This CEREG unsolicited reporting methods.
 */
typedef enum {
  WALTER_MODEM_CEREG_REPORTS_OFF = 0,
  WALTER_MODEM_CEREG_REPORTS_ENABLED = 1,
  WALTER_MODEM_CEREG_REPORTS_ENABLED_WITH_LOCATION = 2,
  WALTER_MODEM_CEREG_REPORTS_ENABLED_WITH_LOCATION_EMM_CAUSE = 3,
  WALTER_MODEM_CEREG_REPORTS_ENABLED_UE_PSM_WITH_LOCATION = 4,
  WALTER_MODEM_CEREG_REPORTS_ENABLED_UE_PSM_WITH_LOCATION_EMM_CAUSE = 5
} WalterModemCEREGReportsType;

/**
 * @brief The SQNMONI cell information reporting scopes.
 */
typedef enum {
  WALTER_MODEM_SQNMONI_REPORTS_SERVING_CELL = 0,
  WALTER_MODEM_SQNMONI_REPORTS_INTRA_FREQUENCY_CELLS = 1,
  WALTER_MODEM_SQNMONI_REPORTS_INTER_FREQUENCY_CELLS = 2,
  WALTER_MODEM_SQNMONI_REPORTS_ALL_CELLS = 7,
  WALTER_MODEM_SQNMONI_REPORTS_SERVING_CELL_WITH_CINR = 9
} WalterModemSQNMONIReportsType;

/**
 * @brief All supported CME error codes.
 */
typedef enum {
  WALTER_MODEM_CME_EQUIPMENT_FAILURE = 0,
  WALTER_MODEM_CME_NO_CONNECTION = 1,
  WALTER_MODEM_CME_PHONE_ADAPTER_LINK_RESERVED = 2,
  WALTER_MODEM_CME_OPERATION_NOT_ALLOWED = 3,
  WALTER_MODEM_CME_OPERATION_NOT_SUPPORTED = 4,
  WALTER_MODEM_CME_PH_SIM_PIN_REQUIRED = 5,
  WALTER_MODEM_CME_PH_FSIM_PIN_REQUIRED = 6,
  WALTER_MODEM_CME_PH_FSIM_PUK_REQUIRED = 7,
  WALTER_MODEM_CME_SIM_NOT_INSERTED = 10,
  WALTER_MODEM_CME_SIM_PIN_REQUIRED = 11,
  WALTER_MODEM_CME_SIM_PUK_REQUIRED = 12,
  WALTER_MODEM_CME_SIM_FAILURE = 13,
  WALTER_MODEM_CME_SIM_BUSY = 14,
  WALTER_MODEM_CME_SIM_WRONG = 15,
  WALTER_MODEM_CME_INCORRECT_PASSWORD = 16,
  WALTER_MODEM_CME_SIM_PIN2_REQUIRED = 17,
  WALTER_MODEM_CME_SIM_PUK2_REQUIRED = 18,
  WALTER_MODEM_CME_MEMORY_FULL = 20,
  WALTER_MODEM_CME_INVALID_INDEX = 21,
  WALTER_MODEM_CME_NOT_FOUND = 22,
  WALTER_MODEM_CME_MEMORY_FAILURE = 23,
  WALTER_MODEM_CME_TEXT_STRING_TOO_LONG = 24,
  WALTER_MODEM_CME_INVALID_CHARS_IN_TEXT_STRING = 25,
  WALTER_MODEM_CME_DIAL_STRING_TOO_LONG = 26,
  WALTER_MODEM_CME_INVALID_CHARS_IN_DIAL_STRING = 27,
  WALTER_MODEM_CME_NO_NETWORK_SERVICE = 30,
  WALTER_MODEM_CME_NETWORK_TIMEOUT = 31,
  WALTER_MODEM_CME_NETWORK_NOT_ALLOWED_EMERGENCY_CALS_ONLY = 32,
  WALTER_MODEM_CME_NETWORK_PERSONALISATION_PIN_REQUIRED = 40,
  WALTER_MODEM_CME_NETWORK_PERSONALISATION_PUK_REQUIRED = 41,
  WALTER_MODEM_CME_NETWORK_SUBSET_PERSONALISATION_PIN_REQUIRED = 42,
  WALTER_MODEM_CME_NETWORK_SUBSET_PERSONALISATION_PUK_REQUIRED = 43,
  WALTER_MODEM_CME_SERVICE_PROVIDER_PERSONALISATION_PIN_REQUIRED = 44,
  WALTER_MODEM_CME_SERVICE_PROVIDER_PERSONALISATION_PUK_REQUIRED = 45,
  WALTER_MODEM_CME_CORPORATE_PERSONALISATION_PIN_REQUIRED = 46,
  WALTER_MODEM_CME_CORPORATE_PERSONALISATION_PUK_REQUIRED = 47,
  WALTER_MODEM_CME_HIDDEN_KEY_REQUIRED = 48,
  WALTER_MODEM_CME_EAP_METHOD_NOT_SUPPORTED = 49,
  WALTER_MODEM_CME_INCORRECT_PARAMETERS = 50,
  WALTER_MODEM_CME_SYSTEM_FAILURE = 60,
  WALTER_MODEM_CME_UNKNOWN_ERROR = 100,
  WALTER_MODEM_CME_UPGRADE_FAILED_GENERAL_ERROR = 528,
  WALTER_MODEM_CME_UPGRADE_FAILED_CORRUPTED_IMAGE = 529,
  WALTER_MODEM_CME_UPGRADE_FAILED_INVALID_SIGNATURE = 530,
  WALTER_MODEM_CME_UPGRADE_FAILED_NETWORK_ERROR = 531,
  WALTER_MODEM_CME_UPGRADE_FAILED_ALREADY_IN_PROGRESS = 532,
  WALTER_MODEM_CME_UPGRADE_CANCEL_FAILED_NO_UPGRADE_IN_PROGRESS = 533,
  WALTER_MODEM_CME_HW_CONFIG_FAILED_GENERAL_ERROR = 540,
  WALTER_MODEM_CME_HW_CONFIG_FAILED_INVALID_FUNCTION = 541,
  WALTER_MODEM_CME_HW_CONFIG_FAILED_INVALID_FUNCTION_PARAM = 542,
  WALTER_MODEM_CME_HW_CONFIG_FAILED_PINS_ALREADY_ASSIGNED = 543,
} WalterModemCMEError;

/**
 * @brief The different states the raw RX response parser can be in.
 */
typedef enum {
  WALTER_MODEM_RSP_PARSER_START_CR,
  WALTER_MODEM_RSP_PARSER_START_LF,
  WALTER_MODEM_RSP_PARSER_DATA,
  WALTER_MODEM_RSP_PARSER_DATA_PROMPT,

#if CONFIG_WALTER_MODEM_ENABLE_HTTP

  WALTER_MODEM_RSP_PARSER_DATA_PROMPT_HTTP,
  WALTER_MODEM_RSP_PARSER_DATA_HTTP_START1,
  WALTER_MODEM_RSP_PARSER_DATA_HTTP_START2,

#endif

  WALTER_MODEM_RSP_PARSER_END_LF,
  WALTER_MODEM_RSP_PARSER_RAW
} WalterModemRspParserState;

/**
 * @brief The types of command supported by the queue task.
 */
typedef enum {
  WALTER_MODEM_CMD_TYPE_TX,
  WALTER_MODEM_CMD_TYPE_TX_WAIT,
  WALTER_MODEM_CMD_TYPE_WAIT,
  WALTER_MODEM_CMD_TYPE_DATA_TX_WAIT
} WalterModemCmdType;

/**
 * @brief The different states the AT command FSM can be in.
 */
typedef enum {
  WALTER_MODEM_CMD_STATE_FREE,
  WALTER_MODEM_CMD_STATE_POOLED,
  WALTER_MODEM_CMD_STATE_NEW,
  WALTER_MODEM_CMD_STATE_PENDING,
  WALTER_MODEM_CMD_STATE_RETRY_AFTER_ERROR,
  WALTER_MODEM_CMD_STATE_SYNC_LOCK_NOTIFIED,
  WALTER_MODEM_CMD_STATE_COMPLETE,
} WalterModemCmdState;

#pragma region ENUMS TEMPERATURE_MONITORING

typedef enum {
  WALTER_MODEM_TEMP_MONITOR_MODE_OFF = 0,
  WALTER_MODEM_TEMP_MONITOR_MODE_ON = 1,
  WALTER_MODEM_TEMP_MONITOR_MODE_ON_EMERGENCY_SHUTDOWN = 2
} WalterModemTempMonitorMode;

typedef enum {
  WALTER_MODEM_TEMP_STATUS_EXTREME_LOW = -2,
  WALTER_MODEM_TEMP_STATUS_WARNING_LOW = -1,
  WALTER_MODEM_TEMP_STATUS_NORMAL = 0,
  WALTER_MODEM_TEMP_STATUS_WARNING_HIGH = 1,
  WALTER_MODEM_TEMP_STATUS_EXTREME_HIGH = 2,
  WALTER_MODEM_TEMP_STATUS_SHUTDOWN = 10
} WalterModemTempStatus;

#pragma endregion // ENUMS TEMPERATURE_MONITORING
#pragma region ENUMS VOLTAGE_MONITORING

typedef enum {
  WALTER_MODEM_VOLTAGE_MONITOR_MODE_DISABLED = 0,
  WALTER_MODEM_VOLTAGE_MONITOR_MODE_ACTIVE = 1,
  WALTER_MODEM_VOLTAGE_MONITOR_MODE_ACTIVE_SHUTDOWN = 2,
  WALTER_MODEM_VOLTAGE_MONITOR_MODE_ACTIVE_SLEEP = 3,
  WALTER_MODEM_VOLTAGE_MONITOR_MODE_ACTIVE_SLEEP_SHUTDOWN = 4
} WalterModemVoltageMonitorMode;

typedef enum {
  WALTER_MODEM_VOLTAGE_STATUS_ABOVE_THRESHOLD = 0,
  WALTER_MODEM_VOLTAGE_STATUS_BELOW_THRESHOLD = 1,
  WALTER_MODEM_VOLTAGE_STATUS_SHUTDOWN = 10
} WalterModemVoltageStatus;

#pragma endregion // ENUMS VOLTAGE_MONITORING
#pragma region ENUMS PDP_CONTEXT

/**
 * @brief This enumeration represents the different states a PDP context can be in.
 */
typedef enum {
  WALTER_MODEM_PDP_CONTEXT_STATE_INACTIVE = 0,
  WALTER_MODEM_PDP_CONTEXT_STATE_ACTIVE = 1,
  WALTER_MODEM_PDP_CONTEXT_STATE_NOT_ATTACHED = 2,
  WALTER_MODEM_PDP_CONTEXT_STATE_ATTACHED = 3
} WalterModemPDPContextState;

/**
 * @brief The supported packet data protocol types.
 */
typedef enum {
  WALTER_MODEM_PDP_TYPE_X25,
  WALTER_MODEM_PDP_TYPE_IP,
  WALTER_MODEM_PDP_TYPE_IPV6,
  WALTER_MODEM_PDP_TYPE_IPV4V6,
  WALTER_MODEM_PDP_TYPE_OSPIH,
  WALTER_MODEM_PDP_TYPE_PPP,
  WALTER_MODEM_PDP_TYPE_NON_IP
} WalterModemPDPType;

/**
 * @brief The supported packet data protocol header compression mechanisms.
 */
typedef enum {
  WALTER_MODEM_PDP_HCOMP_OFF = 0,
  WALTER_MODEM_PDP_HCOMP_ON = 1,
  WALTER_MODEM_PDP_HCOMP_RFC1144 = 2,
  WALTER_MODEM_PDP_HCOMP_RFC2507 = 3,
  WALTER_MODEM_PDP_HCOMP_RFC3095 = 4,
  WALTER_MODEM_PDP_HCOMP_UNSPEC = 99
} WalterModemPDPHeaderCompression;

/**
 * @brief The supported packet data protocol data compression mechanisms.
 */
typedef enum {
  WALTER_MODEM_PDP_DCOMP_OFF = 0,
  WALTER_MODEM_PDP_DCOMP_ON = 1,
  WALTER_MODEM_PDP_DCOMP_V42BIS = 2,
  WALTER_MODEM_PDP_DCOMP_V44 = 3,
  WALTER_MODEM_PDP_DCOMP_UNSPEC = 99
} WalterModemPDPDataCompression;

/**
 * @brief The supported packet data protocol IPv4 address allocation methods.
 */
typedef enum {
  WALTER_MODEM_PDP_IPV4_ALLOC_NAS = 0,
  WALTER_MODEM_PDP_IPV4_ALLOC_DHCP = 1
} WalterModemPDPIPv4AddrAllocMethod;

/**
 * @brief The supported packet data protocol request types.
 */
typedef enum {
  WALTER_MODEM_PDP_REQUEST_NEW_OR_HANDOVER = 0,
  WALTER_MODEM_PDP_REQUEST_EMERGENCY = 1,
  WALTER_MODEM_PDP_REQUEST_NEW = 2,
  WALTER_MODEM_PDP_REQUEST_HANDOVER = 3,
  WALTER_MODEM_PDP_REQUEST_EMERGENCY_HANDOVER = 4,
} WalterModemPDPRequestType;

/**
 * @brief The supported types of P-CSCF discovery in a packet data context.
 */
typedef enum {
  WALTER_MODEM_PDP_PCSCF_AUTO = 0,
  WALTER_MDOEM_PDP_PCSCF_NAS = 1
} WalterModemPDPPCSCFDiscoveryMethod;

/**
 * @brief The authentication protocol used within the PDP context.
 */
typedef enum {
  WALTER_MODEM_PDP_AUTH_PROTO_NONE = 0,
  WALTER_MODEM_PDP_AUTH_PROTO_PAP = 1,
  WALTER_MODEM_PDP_AUTH_PROTO_CHAP = 2
} WalterModemPDPAuthProtocol;

#pragma endregion

/**
 * @brief This enum represents the different implemented response types.
 */
typedef enum {
  WALTER_MODEM_RSP_DATA_TYPE_NO_DATA,
  WALTER_MODEM_RSP_DATA_TYPE_OPSTATE,
  WALTER_MODEM_RSP_DATA_TYPE_RAT,
  WALTER_MODEM_RSP_DATA_TYPE_RSSI,
  WALTER_MODEM_RSP_DATA_TYPE_SIGNAL_QUALITY,
  WALTER_MODEM_RSP_DATA_TYPE_CELL_INFO,
  WALTER_MODEM_RSP_DATA_TYPE_SIM_STATE,
  WALTER_MODEM_RSP_DATA_TYPE_SIM_CARD_ID,
  WALTER_MODEM_RSP_DATA_TYPE_SIM_CARD_IMSI,
  WALTER_MODEM_RSP_DATA_TYPE_CME_ERROR,
  WALTER_MODEM_RSP_DATA_TYPE_PDP_CTX_ID,
  WALTER_MODEM_RSP_DATA_TYPE_BANDSET_CFG_SET,
  WALTER_MODEM_RSP_DATA_TYPE_PDP_ADDR,
  WALTER_MODEM_RSP_DATA_TYPE_SOCKET,
  WALTER_MODEM_RSP_DATA_TYPE_GNSS_ASSISTANCE_DATA,
  WALTER_MODEM_RSP_DATA_TYPE_GNSS_UTC_TIME,
  WALTER_MODEM_RSP_DATA_TYPE_CLOCK,
  WALTER_MODEM_RSP_DATA_TYPE_IDENTITY,
  WALTER_MODEM_RSP_DATA_TYPE_HTTP,
  WALTER_MODEM_RSP_DATA_TYPE_COAP,
  WALTER_MODEM_RSP_DATA_TYPE_MQTT,
  WALTER_MODEM_RSP_DATA_TYPE_TEMPERATURE,
  WALTER_MODEM_RSP_DATA_TYPE_VOLTAGE
} WalterModemRspDataType;

/**
 * @brief The supported network selection modes.
 */
typedef enum {
  WALTER_MODEM_NETWORK_SEL_MODE_AUTOMATIC = 0,
  WALTER_MODEM_NETWORK_SEL_MODE_MANUAL = 1,
  WALTER_MODEM_NETWORK_SEL_MODE_UNREGISTER = 2,
  WALTER_MODEM_NETWORK_SEL_MODE_MANUAL_AUTO_FALLBACK = 4
} WalterModemNetworkSelMode;

/**
 * @brief The supported network operator formats.
 */
typedef enum {
  WALTER_MODEM_OPERATOR_FORMAT_LONG_ALPHANUMERIC = 0,
  WALTER_MODEM_OPERATOR_FORMAT_SHORT_ALPHANUMERIC = 1,
  WALTER_MODEM_OPERATOR_FORMAT_NUMERIC = 2
} WalterModemOperatorFormat;

/**
 * @brief This enumeration represents the different bands that the modem can support. The enum can
 * be used as a mask over the 'bands' member in a band selection configuration to check if the band
 * is configured.
 */
typedef enum {
  WALTER_MODEM_BAND_B1 = 0x00001,
  WALTER_MODEM_BAND_B2 = 0x00002,
  WALTER_MODEM_BAND_B3 = 0x00004,
  WALTER_MODEM_BAND_B4 = 0x00008,
  WALTER_MODEM_BAND_B5 = 0x00010,
  WALTER_MODEM_BAND_B8 = 0x00020,
  WALTER_MODEM_BAND_B12 = 0x00040,
  WALTER_MODEM_BAND_B13 = 0x00080,
  WALTER_MODEM_BAND_B14 = 0x00100,
  WALTER_MODEM_BAND_B17 = 0x00200,
  WALTER_MODEM_BAND_B18 = 0x00400,
  WALTER_MODEM_BAND_B19 = 0x00800,
  WALTER_MODEM_BAND_B20 = 0x01000,
  WALTER_MODEM_BAND_B25 = 0x02000,
  WALTER_MODEM_BAND_B26 = 0x04000,
  WALTER_MODEM_BAND_B28 = 0x08000,
  WALTER_MODEM_BAND_B66 = 0x10000,
  WALTER_MODEM_BAND_B71 = 0x20000,
  WALTER_MODEM_BAND_B85 = 0x40000,
} WalterModemBand;

/**
 * @brief The supported PSM modes.
 */
typedef enum {
  WALTER_MODEM_PSM_DISABLE = 0,
  WALTER_MODEM_PSM_ENABLE = 1,
  WALTER_MODEM_PSM_RESET = 2
} WalterModemPSMMode;

/**
 * @brief The supported eDRX modes.
 */
typedef enum {
  WALTER_MODEM_EDRX_DISABLE = 0,
  WALTER_MODEM_EDRX_ENABLE = 1,
  WALTER_MODEM_EDRX_ENABLE_WITH_RESULT = 2,
  WALTER_MODEM_EDRX_RESET = 3
} WalterModemEDRXMode;

/**
 * @brief The TLS version.
 */
typedef enum {
  WALTER_MODEM_TLS_VERSION_10 = 0,
  WALTER_MODEM_TLS_VERSION_11 = 1,
  WALTER_MODEM_TLS_VERSION_12 = 2,
  WALTER_MODEM_TLS_VERSION_13 = 3,
  WALTER_MODEM_TLS_VERSION_RESET = 255
} WalterModemTlsVersion;

/**
 * @brief The TLS validation policy.
 */
typedef enum {
  WALTER_MODEM_TLS_VALIDATION_NONE = 0,
  WALTER_MODEM_TLS_VALIDATION_CA = 1,
  WALTER_MODEM_TLS_VALIDATION_URL = 4,
  WALTER_MODEM_TLS_VALIDATION_URL_AND_CA = 5
} WalterModemTlsValidation;

/**
 * @brief In case of an NB-IoT connection the RAI (Release Assistance Information). The RAI is used
 * to indicate to the network (MME) if there are going to be other transmissions or not.
 */
typedef enum {
  WALTER_MODEM_RAI_NO_INFO = 0,
  WALTER_MODEM_RAI_NO_FURTHER_RXTX_EXPECTED = 1,
  WALTER_MODEM_RAI_ONLY_SINGLE_RXTX_EXPECTED = 2
} WalterModemRAI;

#pragma region ENUMS PROTO
#pragma region ENUMS PROTO SOCKETS
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

/**
 * @brief The state of a socket.
 */
typedef enum {
  WALTER_MODEM_SOCKET_STATE_FREE = 0,
  WALTER_MODEM_SOCKET_STATE_RESERVED = 1,
  WALTER_MODEM_SOCKET_STATE_READY = 2,
  WALTER_MODEM_SOCKET_STATE_CLOSED = 3,
  WALTER_MODEM_SOCKET_STATE_OPENED = 4,
  WALTER_MODEM_SOCKET_STATE_PENDING_NO_DATA = 5,
  WALTER_MODEM_SOCKET_STATE_PENDING_WITH_DATA = 6,
  WALTER_MODEM_SOCKET_STATE_LISTENING = 7,
  WALTER_MODEM_SOCKET_STATE_INCOMMING_CONNECTION = 8,
  WALTER_MODEM_SOCKET_STATE_SUSPENDED = 9
} WalterModemSocketState;

/**
 * @brief The protocol that us used by the socket.
 */
typedef enum {
  WALTER_MODEM_SOCKET_PROTO_TCP = 0,
  WALTER_MODEM_SOCKET_PROTO_UDP = 1
} WalterModemSocketProto;

/**
 * @brief Possible methodologies on how a socket handles data from other hosts besides the
 * IP-address and remote port it is configured for.
 */
typedef enum {
  WALTER_MODEM_ACCEPT_ANY_REMOTE_DISABLED = 0,
  WALTER_MODEM_ACCEPT_ANY_REMOTE_RX_ONLY = 1,
  WALTER_MODEM_ACCEPT_ANY_REMOTE_RX_AND_TX = 2
} WalterModemSocketAcceptAnyRemote;

/**
 * @brief This enumeration determines how the SQNSRING message should be formatted.
 */
typedef enum {
  WALTER_MODEM_SOCKET_RING_MODE_NORMAL = 0,
  WALTER_MODEM_SOCKET_RING_MODE_DATA_AMOUNT = 1,

  /**
   * @brief The ring event carries the received bytes in its data, up to 1500 per event. Requires
   * WALTER_MODEM_SOCKET_RECV_MODE_TEXT.
   */
  WALTER_MODEM_SOCKET_RING_MODE_DATA_VIEW = 2
} WalterModemSocketRingMode;

/**
 * @brief This enumeration determines in what way the data should be returned
 */
typedef enum {
  WALTER_MODEM_SOCKET_RECV_MODE_TEXT = 0,
  WALTER_MODEM_SOCKET_RECV_MODE_HEX = 1
} WalterModemSocketRecvMode;

/**
 * @brief This enumeration determines whether an incoming socket connection should be auto
 * accepted
 */
typedef enum {
  WALTER_MODEM_SOCKET_LISTEN_MODE_DISABLED = 0,
  WALTER_MODEM_SOCKET_LISTEN_MODE_ENABLED = 1
} WalterModemSocketListenMode;

/**
 * @brief This enumeration determines how the send data should be expected
 */
typedef enum {
  WALTER_MODEM_SOCKET_SEND_MODE_TEXT,
  WALTER_MODEM_SOCKET_SEND_MODE_HEX,
} WalterModemsocketSendMode;

/**
 * @brief This enumeration represents the listen state of the socket
 */
typedef enum {
  WALTER_MODEM_SOCKET_LISTEN_STATE_CLOSE,
  WALTER_MODEM_SOCKET_LISTEN_STATE_IPV4,
  WALTER_MODEM_SOCKET_LISTEN_STATE_IPV6
} WalterModemSocketListenState;

typedef enum {
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_OK = 0,
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_NO_CARRIER = -1,
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_UNKNOWN = -2,
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_CONNECTION_REFUSED = -3,
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_AUTHENTICATION_REJECTED = -4,
  WALTER_MODEM_SOCKET_CONNECTION_RESULT_TLS_ERROR = -5,
} WMURCSocketConnRC;

#endif
#pragma endregion
#pragma region ENUMS PROTO GNSS
#if CONFIG_WALTER_MODEM_ENABLE_GNSS

/**
 * @brief The GNSS location modus. When set to 'on-device location' the GNSS subsystem will compute
 * position and speed and estimate the error on these parameters.
 */
typedef enum { WALTER_MODEM_GNSS_LOC_MODE_ON_DEVICE_LOCATION = 0 } WalterModemGNSSLocMode;

/**
 * @brief The possible sensitivity settings use by Walter's GNSS receiver. This sets the amount of
 * time that the receiver is actually on. More sensitivity requires more power.
 */
typedef enum {
  WALTER_MODEM_GNSS_SENS_MODE_LOW = 1,
  WALTER_MODEM_GNSS_SENS_MODE_MEDIUM = 2,
  WALTER_MODEM_GNSS_SENS_MODE_HIGH = 3
} WalterModemGNSSSensMode;

/**
 * @brief The possible GNSS acquistion modes. In a cold or warm start situation Walter has no clue
 * where he is on earth. In hot start mode Walter must know where he is within 100km. When no
 * ephemerides are available and/or the time is not known cold start will be used automatically.
 */
typedef enum {
  WALTER_MODEM_GNSS_ACQ_MODE_COLD_WARM_START = 0,
  WALTER_MODEM_GNSS_ACQ_MODE_HOT_START = 1
} WalterModemGNSSAcqMode;

/**
 * @brief The supported actions that Walter's GNSS can execute.
 */
typedef enum {
  WALTER_MODEM_GNSS_ACTION_GET_SINGLE_FIX = 0,
  WALTER_MODEM_GNSS_ACTION_CANCEL = 1
} WalterModemGNSSAction;

/**
 * @brief The possible GNSS fix statuses.
 */
typedef enum {
  WALTER_MODEM_GNSS_FIX_STATUS_READY = 0,
  WALTER_MODEM_GNSS_FIX_STATUS_STOPPED_BY_USER = 1,
  WALTER_MODEM_GNSS_FIX_STATUS_NO_RTC = 2,
  WALTER_MODEM_GNSS_FIX_STATUS_LTE_CONCURRENCY = 3
} WMGNSSFixStatus;

/**
 * @brief The possible GNSS assistance types.
 */
typedef enum {
  WALTER_MODEM_GNSS_ASSISTANCE_TYPE_ALMANAC = 0,
  WALTER_MODEM_GNSS_ASSISTANCE_TYPE_REALTIME_EPHEMERIS,
  WALTER_MODEM_GNSS_ASSISTANCE_TYPE_PREDICTED_EPHEMERIS,
  WALTER_MODEM_GNSS_ASSISTANCE_TYPE_COUNT
} WMGNSSAssistanceType;

#endif
#pragma endregion
#pragma region ENUMS PROTO COAP
#if CONFIG_WALTER_MODEM_ENABLE_COAP

/**
 * @brief The possible option codes for the CoAP message.
 */
typedef enum {
  WALTER_MODEM_COAP_OPT_CODE_IF_MATCH = 1,
  WALTER_MODEM_COAP_OPT_CODE_URI_HOST = 3,
  WALTER_MODEM_COAP_OPT_CODE_ETAG = 4,
  WALTER_MODEM_COAP_OPT_CODE_IF_NONE_MATCH = 5,
  WALTER_MODEM_COAP_OPT_CODE_OBSERVE = 6,
  WALTER_MODEM_COAP_OPT_CODE_URI_PORT = 7,
  WALTER_MODEM_COAP_OPT_CODE_LOCATION_PATH = 8,
  WALTER_MODEM_COAP_OPT_CODE_URI_PATH = 11,
  WALTER_MODEM_COAP_OPT_CODE_CONTENT_TYPE = 12,
  WALTER_MODEM_COAP_OPT_CODE_MAX_AGE = 14,
  WALTER_MODEM_COAP_OPT_CODE_URI_QUERY = 15,
  WALTER_MODEM_COAP_OPT_CODE_ACCEPT = 17,
  WALTER_MODEM_COAP_OPT_CODE_TOKEN = 19,
  WALTER_MODEM_COAP_OPT_CODE_LOCATION_QUERY = 20,
  WALTER_MODEM_COAP_OPT_CODE_BLOCK2 = 23,
  WALTER_MODEM_COAP_OPT_CODE_SIZE2 = 28,
  WALTER_MODEM_COAP_OPT_CODE_PROXY_URI = 35,
  WALTER_MODEM_COAP_OPT_CODE_SIZE1 = 60
} WalterModemCoapOptCode;

/**
 * @brief The possible option values for the CoAP message.
 */
typedef enum {
  WALTER_MODEM_COAP_OPT_VALUE_TEXT_PLAIN = 0,
  WALTER_MODEM_COAP_OPT_VALUE_TEXT_XML = 1,
  WALTER_MODEM_COAP_OPT_VALUE_TEXT_CSV = 2,
  WALTER_MODEM_COAP_OPT_VALUE_TEXT_HTML = 3,
  WALTER_MODEM_COAP_OPT_VALUE_IMAGE_GIF = 21,
  WALTER_MODEM_COAP_OPT_VALUE_IMAGE_JPEG = 22,
  WALTER_MODEM_COAP_OPT_VALUE_IMAGE_PNG = 23,
  WALTER_MODEM_COAP_OPT_VALUE_IMAGE_TIFF = 24,
  WALTER_MODEM_COAP_OPT_VALUE_AUDIO_RAW = 25,
  WALTER_MODEM_COAP_OPT_VALUE_VIDEO_RAW = 26,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_LINK_FORMAT = 40,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_XML = 41,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_OCTET_STREAM = 42,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_RDF_XML = 43,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_SOAP_XML = 44,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_ATOM_XML = 45,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_XMPP_XML = 46,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_EXI = 47,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_FASTINFOSET = 48,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_SOAP_FASTINFOSET = 49,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_JSON = 50,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_X_OBIX_BINARY = 51,
  WALTER_MODEM_COAP_OPT_VALUE_APPLICATION_CBOR = 60
} WalterModemCoapOptValue;

/**
 * @brief The possible option values for the CoAP message.
 */
typedef enum {
  /**
   * @brief Set of overwrite an option.
   */
  WALTER_MODEM_COAP_OPT_SET = 0,

  /**
   * @brief Delete one or all options.
   */
  WALTER_MODEM_COAP_OPT_DELETE = 1,

  /**
   * @brief Read a single option.
   */
  WALTER_MODEM_COAP_OPT_READ = 2,

  /**
   * @brief Allows adding more values to repeatable options.
   */
  WALTER_MODEM_COAP_OPT_EXTEND = 3
} WalterModemCoapOptAction;

/**
 * @brief The possible CoAP send types.
 */
typedef enum {
  WALTER_MODEM_COAP_SEND_TYPE_CON = 0,
  WALTER_MODEM_COAP_SEND_TYPE_NON = 1,
  WALTER_MODEM_COAP_SEND_TYPE_ACK = 2,
  WALTER_MODEM_COAP_SEND_TYPE_RST = 3
} WalterModemCoapSendType;

/**
 * @brief The possible CoAP send methods.
 */
typedef enum {
  WALTER_MODEM_COAP_SEND_METHOD_NONE = 0,
  WALTER_MODEM_COAP_SEND_METHOD_GET = 1,
  WALTER_MODEM_COAP_SEND_METHOD_POST = 2,
  WALTER_MODEM_COAP_SEND_METHOD_PUT = 3,
  WALTER_MODEM_COAP_SEND_METHOD_DELETE = 4,
  WALTER_MODEM_COAP_SEND_RSP_CODE_CREATED = 201,
  WALTER_MODEM_COAP_SEND_RSP_CODE_DELETED = 202,
  WALTER_MODEM_COAP_SEND_RSP_CODE_VALID = 203,
  WALTER_MODEM_COAP_SEND_RSP_CODE_CHANGED = 204,
  WALTER_MODEM_COAP_SEND_RSP_CODE_CONTENT = 205,
  WALTER_MODEM_COAP_SEND_RSP_CODE_CONTINUE = 231,
  WALTER_MODEM_COAP_SEND_RSP_CODE_BAD_REQUEST = 400,
  WALTER_MODEM_COAP_SEND_RSP_CODE_UNAUTHORIZED = 401,
  WALTER_MODEM_COAP_SEND_RSP_CODE_BAD_OPTION = 402,
  WALTER_MODEM_COAP_SEND_RSP_CODE_FORBIDDEN = 403,
  WALTER_MODEM_COAP_SEND_RSP_CODE_NOT_FOUND = 404,
  WALTER_MODEM_COAP_SEND_RSP_CODE_METHOD_NOT_ALLOWED = 405,
  WALTER_MODEM_COAP_SEND_RSP_CODE_NOT_ACCEPTABLE = 406,
  WALTER_MODEM_COAP_SEND_RSP_CODE_PRECONDITION_FAILED = 412,
  WALTER_MODEM_COAP_SEND_RSP_CODE_REQUEST_ENTITY_TOO_LARGE = 413,
  WALTER_MODEM_COAP_SEND_RSP_CODE_UNSUPPORTED_MEDIA_TYPE = 415,
  WALTER_MODEM_COAP_SEND_RSP_CODE_INTERNAL_SERVER_ERROR = 500,
  WALTER_MODEM_COAP_SEND_RSP_CODE_NOT_IMPLEMENTED = 501,
  WALTER_MODEM_COAP_SEND_RSP_CODE_BAD_GATEWAY = 502,
  WALTER_MODEM_COAP_SEND_RSP_CODE_SERVICE_UNAVAILABLE = 503,
  WALTER_MODEM_COAP_SEND_RSP_CODE_GATEWAY_TIMEOUT = 504,
  WALTER_MODEM_COAP_SEND_RSP_CODE_PROXYING_NOT_SUPPORTED = 505
} WalterModemCoapSendMethodRsp;

#endif
#pragma endregion
#pragma region ENUMS PROTO MQTT
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief Enum containing the MQTT response codes.
 */
typedef enum {
  WALTER_MODEM_MQTT_SUCCESS = 0,
  WALTER_MODEM_MQTT_NOMEM = -1,
  WALTER_MODEM_MQTT_PROTOCOL = -2,
  WALTER_MODEM_MQTT_INVAL = -3,
  WALTER_MODEM_MQTT_NO_CONN = -4,
  WALTER_MODEM_MQTT_CONN_REFUSED = -5,
  WALTER_MODEM_MQTT_NOT_FOUND = -6,
  WALTER_MODEM_MQTT_CONN_LOST = -7,
  WALTER_MODEM_MQTT_TLS = -8,
  WALTER_MODEM_MQTT_PAYLOAD_SIZE = -9,
  WALTER_MODEM_MQTT_NOT_SUPPORTED = -10,
  WALTER_MODEM_MQTT_AUTH = -11,
  WALTER_MODEM_MQTT_ACL_DENIED = -12,
  WALTER_MODEM_MQTT_UNKNOWN = -13,
  WALTER_MODEM_MQTT_ERRNO = -14,
  WALTER_MODEM_MQTT_EAI = -15,
  WALTER_MODEM_MQTT_PROXY = -16,
  WALTER_MODEM_MQTT_UNAVAILABLE = -17
} WMMQTTConnRC;

#endif
#pragma endregion
#pragma region ENUMS PROTO HTTP
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

/**
 * @brief The state of a http context.
 */
typedef enum {
  WALTER_MODEM_HTTP_CONTEXT_STATE_IDLE,
  WALTER_MODEM_HTTP_CONTEXT_STATE_EXPECT_RING,
  WALTER_MODEM_HTTP_CONTEXT_STATE_GOT_RING
} WalterModemHttpContextState;

/**
 * @brief The possible commands for a HTTP query operation.
 */
typedef enum {
  WALTER_MODEM_HTTP_QUERY_CMD_GET,
  WALTER_MODEM_HTTP_QUERY_CMD_HEAD,
  WALTER_MODEM_HTTP_QUERY_CMD_DELETE
} WalterModemHttpQueryCmd;

/**
 * @brief The possible commands for a HTTP send operation.
 */
typedef enum {
  WALTER_MODEM_HTTP_SEND_CMD_POST,
  WALTER_MODEM_HTTP_SEND_CMD_PUT
} WalterModemHttpSendCmd;

/**
 * @brief The possible post params for a HTTP send operation.
 */
typedef enum {
  WALTER_MODEM_HTTP_POST_PARAM_URL_ENCODED = 0,
  WALTER_MODEM_HTTP_POST_PARAM_TEXT_PLAIN = 1,
  WALTER_MODEM_HTTP_POST_PARAM_OCTET_STREAM = 2,
  WALTER_MODEM_HTTP_POST_PARAM_FORM_DATA = 3,
  WALTER_MODEM_HTTP_POST_PARAM_JSON = 4,
  WALTER_MODEM_HTTP_POST_PARAM_UNSPECIFIED = 99
} WalterModemHttpPostParam;

#endif
#pragma endregion
#pragma endregion
#pragma region ENUMS EVENT_TYPES

/**
 * @brief The different types of events supported by the library.
 */
typedef enum {
  /**
   * @brief Network registration related events.
   */
  WALTER_MODEM_EVENT_TYPE_NETWORK = 0,

  /**
   * @brief System related events.
   */
  WALTER_MODEM_EVENT_TYPE_SYSTEM,

  /**
   * @brief GNSS related events.
   */
  WALTER_MODEM_EVENT_TYPE_GNSS,

  /**
   * @brief MQTT related events.
   */
  WALTER_MODEM_EVENT_TYPE_MQTT,

  /**
   * @brief HTTP related events.
   */
  WALTER_MODEM_EVENT_TYPE_HTTP,

  /**
   * @brief CoAP related events.
   */
  WALTER_MODEM_EVENT_TYPE_COAP,

  /**
   * @brief Socket related events.
   */
  WALTER_MODEM_EVENT_TYPE_SOCKET,

  /**
   * @brief Temperature related events.
   */
  WALTER_MODEM_EVENT_TYPE_TEMPERATURE,

  /**
   * @brief Voltage related events.
   */
  WALTER_MODEM_EVENT_TYPE_VOLTAGE,

  /**
   * @brief The number of event types supported by the library.
   */
  WALTER_MODEM_EVENT_TYPE_COUNT
} WalterModemEventType;

/**
 * @brief This enumeration groups the different types of system events.
 */
typedef enum {
  WALTER_MODEM_SYSTEM_EVENT_STARTED,
} WalterModemEventSystemType;

/**
 * @brief This enumeration groups the different types of network registration events.
 */
typedef enum {
  WALTER_MODEM_NETWORK_EVENT_REG_STATE_CHANGE,
  WALTER_MODEM_NETWORK_EVENT_EDRX_RECEIVED,
} WMNetworkEventType;

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

/**
 * @brief This enumeration groups the different types of GNSS URCs.
 */
typedef enum {
  WALTER_MODEM_GNSS_EVENT_FIX,
  WALTER_MODEM_GNSS_EVENT_STATUS,
  WALTER_MODEM_GNSS_EVENT_ASSISTANCE
} WMGNSSEventType;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief This enumeration groups the different types of MQTT URCs.
 */
typedef enum {
  WALTER_MODEM_MQTT_EVENT_CONNECTED,
  WALTER_MODEM_MQTT_EVENT_DISCONNECTED,
  WALTER_MODEM_MQTT_EVENT_SUBSCRIBED,
  WALTER_MODEM_MQTT_EVENT_PUBLISHED,
  WALTER_MODEM_MQTT_EVENT_MESSAGE,
  WALTER_MODEM_MQTT_EVENT_MEMORY_FULL,
} WMMQTTEventType;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

/**
 * @brief This enumeration groups the different types of HTTP URCs.
 */
typedef enum {
  WALTER_MODEM_HTTP_EVENT_CONNECTED,
  WALTER_MODEM_HTTP_EVENT_DISCONNECTED,
  WALTER_MODEM_HTTP_EVENT_CONNECTION_CLOSED,
  WALTER_MODEM_HTTP_EVENT_RING
} WMHTTPEventType;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

/**
 * @brief This enumeration groups the different types of CoAP URCs.
 */
typedef enum {
  WALTER_MODEM_COAP_EVENT_CONNECTED,
  WALTER_MODEM_COAP_EVENT_CLOSED,
  WALTER_MODEM_COAP_EVENT_RING
} WMCoAPEventType;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

/**
 * @brief This enumeration groups the different types of Socket URCs.
 */
typedef enum {
  WALTER_MODEM_SOCKET_EVENT_DISCONNECTED,
  WALTER_MODEM_SOCKET_EVENT_RING
} WMSocketEventType;

#endif
#pragma endregion
#pragma endregion
#pragma region STRUCTS

/**
 * @brief A simple buffer structure for various purposes.
 */
typedef struct {
  uint8_t* data;
  size_t size;
} Buffer;

#pragma region STRUCTS OPERATOR
/**
 * @brief This structure represents an operator.
 */
typedef struct {
  /**
   * @brief The format in which the operator is stored.
   */
  WalterModemOperatorFormat format;

  /**
   * @brief The name of the operator.
   */
  char name[WALTER_MODEM_OPERATOR_BUF_SIZE];
} WalterModemOperator;

#pragma endregion
#pragma region STRUCTS CLOCK_INFO

typedef struct {
  /**
   * @brief Unix timestamp of the current time and date in the modem.
   */
  int64_t epochTime;

  /**
   * @brief Timezone offset in seconds
   */
  int32_t timeZoneOffset;
} WalterModemClockInfo;

#pragma endregion
#pragma region STRUCTS BAND_SELECTION

/**
 * @brief This structure represents a band selection for a given RAT and operator.
 */
typedef struct {
  /**
   * @brief The radio access technology for which the bands are configured.
   */
  WalterModemRAT rat;

  /**
   * @brief The mobile network operator or "3GGP" or "standard" for unknown or generic operators.
   */
  WalterModemOperator netOperator;

  /**
   * @brief When the bit is set the respective band is configured to be used. The bands are B1,
   * B2, B3, B4, B5, B8, B12, B13, B14, B17, B18, B19, B20, B25, B26, B28, B66, B71, B85. For
   * example to check if B1 is configured one must do 'bands & 0x01';
   */
  uint32_t bands;
} WalterModemBandSelection;

/**
 * @brief This structure represents a configuration set of band selection configurations for one or
 * more <RAT,operator> combinations.
 */
typedef struct {
  /**
   * @brief The number of configurations in the set.
   */
  uint8_t count;

  /**
   * @brief The set of band selection configurations.
   */
  WalterModemBandSelection config[WALTER_MODEM_MAX_BANDSEL_SETSIZE];
} WalterModemBandSelectionConfigSet;

#pragma endregion
#pragma region STRUCTS SIM_ID

/**
 * @brief This structure groups the SIM card identifiers.
 */
typedef struct {
  /**
   * @brief A 0-terminated string representation of the SIM ICCID.
   */
  char iccid[23];

  /**
   * @brief A 0-terminated string representation of the SIM eUICCID.
   */
  char euiccid[33];
} WalterModemSIMCardID;

/**
 * @brief This structure contains the IMEI, IMEISV and SVN identity of the modem.
 */
typedef struct {
  /**
   * @brief A 0-terminated string representation of the IMEI number.
   */
  char imei[16];

  /**
   * @brief A 0-terminated string representation of the IMEISV number.
   */
  char imeisv[17];

  /**
   * @brief A 0-terminated string representation of the SVN number.
   */
  char svn[3];
} WalterModemIdentity;

#pragma endregion
#pragma region STRUCTS PDP_CONTEXT

/**
 * @brief This structure represents the two addresses that a certain PDP context can have.
 */
typedef struct {
  /**
   * @brief The ID of the context which owns the addresses.
   */
  int pdpCtxId;

  /**
   * @brief Pointer to a 0-terminated string with the first address.
   */
  const char* pdpAddress;

  /**
   * @brief Pointer to a 0-terminated string with the seconds address.
   */
  const char* pdpAddress2;
} WalterModemPDPAddressList;

/**
 * @brief This structure represents a PDP context.
 *
 * Defaults that are not zero are set by WalterModem::_pdpContextReset() rather than by member
 * initializers, which would store the whole context set in the firmware image.
 */
typedef struct {
  /**
   * @brief The state of the PDP context.
   */
  WalterModemPDPContextState state = WALTER_MODEM_PDP_CONTEXT_STATE_INACTIVE;

  /**
   * @brief The ID of this PDP data context.
   */
  int id = 0;

  /**
   * @brief The type of packet data protocol, IP by default.
   */
  WalterModemPDPType type;

  /**
   * @brief The APN to use.
   */
  char apn[WALTER_MODEM_APN_BUF_SIZE] = { 0 };

  /**
   * @brief The PDP address of this context.
   */
  char pdpAddress[WALTER_MODEM_PDP_ADDR_BUF_SIZE] = { 0 };

  /**
   * @brief A secondary IPv6 PDP address when dual stack is enabled.
   */
  char pdpAddress2[WALTER_MODEM_PDP_ADDR_BUF_SIZE] = { 0 };

  /**
   * @brief The header compression used in the PDP context, unspecified by default.
   */
  WalterModemPDPHeaderCompression headerComp;

  /**
   * @brief The data compression method used in the PDP context, unspecified by default.
   */
  WalterModemPDPDataCompression dataComp;

  /**
   * @brief The IPv4 address allocation method used in the PDP context.
   */
  WalterModemPDPIPv4AddrAllocMethod ipv4AllocMethod = WALTER_MODEM_PDP_IPV4_ALLOC_NAS;

  /**
   * @brief The packet data protocol request type.
   */
  WalterModemPDPRequestType requestType = WALTER_MODEM_PDP_REQUEST_NEW_OR_HANDOVER;

  /**
   * @brief The method to use for P-CSCF discovery.
   */
  WalterModemPDPPCSCFDiscoveryMethod pcscfMethod = WALTER_MODEM_PDP_PCSCF_AUTO;

  /**
   * @brief This flag must be set when the PDP context is used for IM CN subsystem-related
   * signalling.
   */
  bool forIMCN = false;

  /**
   * @brief This flag is set when the PDP context should use Non-Access Stratum (NAS) Signalling
   * Low Priority Indication (NSLPI).
   */
  bool useNSLPI = false;

  /**
   * @brief When this flag is set the Protocol Configuration Options (PCO) are requested to be
   * protected.
   */
  bool useSecurePCO = false;

  /**
   * @brief When this flag is set the PDP context will use NAS signalling to discover the MTU.
   */
  bool useNASIPv4MTUDiscovery = false;

  /**
   * @brief This flag should be set when the system supports local IP addresses in the Traffic
   * Flow Template (TFT).
   */
  bool useLocalAddrInd = false;

  /**
   * @brief This flag should be set when NAS should be used to discovery the MTU of non-IP PDP
   * contexts.
   */
  bool useNASNonIPMTUDiscovery = false;

  /**
   * @brief The authentication protocol used to activate the PDP, typically the APN authentication
   * method.
   */
  WalterModemPDPAuthProtocol auth_proto = WALTER_MODEM_PDP_AUTH_PROTO_NONE;

  /**
   * @brief The user to authenticate.
   */
  char auth_user[WALTER_MODEM_PDP_AUTH_USER_BUF_SIZE] = { 0 };

  /**
   * @brief The password to authenticate.
   */
  char auth_pass[WALTER_MODEM_PDP_AUTH_PASS_BUF_SIZE] = { 0 };
} walter_modem_pdp_context_t;

#pragma endregion
#pragma region STRUCTS PROTO
#pragma region STRUCTS PROTO COAP
#if CONFIG_WALTER_MODEM_ENABLE_COAP

/**
 * @brief This strucure represents the data in a walter coap message received.
 */
typedef struct {
  /**
   * @brief The id of the message.
   */
  int messageId;

  /**
   * @brief The token of the message.
   */
  const char* token;

  /**
   * @brief The CoAP connection type.
   */
  WalterModemCoapSendType type;

  /**
   * @brief This type contains the response code or method of the message.
   */
  WalterModemCoapSendMethodRsp methodRsp;

  /**
   * @brief The length of the payload data.
   *
   */
  int length;

  /**
   * @brief The payload of the message.
   */
  uint8_t* payload;
} WalterModemCoapMessage;

/**
 * @brief This strucure represents a CoAP response.
 */
typedef struct {
  /**
   * @brief Profile id as received from the modem.
   */
  uint8_t profileId;

  /**
   * @brief The CoAP message id.
   */
  uint16_t messageId;

  /**
   * @brief The CoAP send type (CON NON ACK RST).
   */
  WalterModemCoapSendType sendType;

  /**
   * @brief The CoAP method or response code.
   */
  WalterModemCoapSendMethodRsp methodRsp;

  /**
   * @brief The length of the response.
   */
  uint16_t length;
} WalterModemCoapResponse;

/**
 * @brief This structure represents an incoming CoAP message indication.
 */
typedef struct {
  /**
   * @brief Message id (initialized 0 so message id 0 is not permitted in our CoAP implementation)
   */
  uint16_t messageId;

  /**
   * @brief The CoAP send type (CON/NON/ACK/RST).
   */
  WalterModemCoapSendType sendType;

  /**
   * @brief The method or response code.
   */
  WalterModemCoapSendMethodRsp methodRsp;

  /**
   * @brief The CoAP message size.
   */
  uint16_t length;
} WalterModemCoAPRing;

/**
 * @brief This structure represents a CoAP context with it's current state info.
 */
typedef struct {
  /**
   * @brief Connection status: connected or disconnected
   */
  bool connected;
} WalterModemCoapContext;

#endif
#pragma endregion
#pragma region STRUCTS PROTO GNSS
#if CONFIG_WALTER_MODEM_ENABLE_GNSS

/**
 * @brief This structure represents a GNSS satellite.
 */
typedef struct {
  /**
   * @brief The number of the satellite.
   */
  uint8_t satNo;

  /**
   * @brief The CN0 signal strength of the satellite in dB/Hz. The minimum required signal
   * strength is 30dB/Hz.
   */
  uint8_t signalStrength;
} WMGNSSSat;

/**
 * @brief This structure represents a GNSS fix.
 */
typedef struct {
  /**
   * @brief The status of the fix.
   */
  WMGNSSFixStatus status;

  /**
   * @brief The id of the fix, always in [0-9].
   */
  uint8_t fixId;

  /**
   * @brief The time of the fix as a unix timestamp.
   */
  int64_t timestamp;

  /**
   * @brief The number of milliseconds used to get the fix.
   */
  uint32_t timeToFix;

  /**
   * @brief The estimated horizontal confidence of the fix in meters.
   */
  double estimatedConfidence;

  /**
   * @brief The latitude of the fix.
   */
  double latitude;

  /**
   * @brief The longitude of the fix.
   */
  double longitude;

  /**
   * @brief The height above sea level.
   */
  double height;

  /**
   * @brief The speed in northern direction in meters per second.
   */
  double northSpeed;

  /**
   * @brief The speed in eastern direction in meters per second.
   */
  double eastSpeed;

  /**
   * @brief The downwards speed in meters per second.
   */
  double downSpeed;

  /**
   * @brief The number of received satellites.
   */
  uint8_t satCount;

  /**
   * @brief Satelite numbers and reception strength.
   */
  WMGNSSSat sats[WALTER_MODEM_GNSS_MAX_SATS];
} WMGNSSFixEvent;

/**
 * @brief This structure contains GNSS assistance metadata.
 */
typedef struct {
  /**
   * @brief The type of assistance the details are about.
   */
  WMGNSSAssistanceType type;

  /**
   * @brief True when this type of assistance data is available.
   */
  bool available;

  /**
   * @brief The number of seconds since the last update of this type of assistance data.
   */
  int32_t lastUpdate;

  /**
   * @brief The number of seconds before this type of assistance data should be updated in order
   * not to degrade the GNSS performance.
   */
  int32_t timeToUpdate;

  /**
   * @brief The number of seconds after which this type of assistance data expires and cannot be
   * used by the GNSS system.
   */
  int32_t timeToExpire;
} WMGNSSAssistance;

#endif
#pragma endregion
#pragma region STRUCTS PROTO HTTP
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

/**
 * @brief This strucure represents a HTTP response.
 */
typedef struct {
  /*
   * @brief The HTTP status code including our own code to indicate errors during httpDidRing.
   */
  uint16_t httpStatus;

  /**
   * @brief The HTTP content length.
   */
  uint16_t contentLength;
} WalterModemHttpResponse;

/**
 * @brief This structure represents a HTTP context with it's current state info.
 */
typedef struct {
  /**
   * @brief Connection status: connected or disconnected (only relevant for TLS where you first
   * need to call httpConnect and poll until connected jumps to true)
   */
  bool connected;

  /**
   * @brief Context state: idle, expecting ring, got ring
   */
  WalterModemHttpContextState state;

  /**
   * @brief Last incoming ring: http status code
   */
  uint16_t httpStatus;

  /**
   * @brief Last incoming ring: length
   */
  uint16_t contentLength;

  /**
   * @brief Target buffer to hold content type header after ring URC
   */
  char* contentType;

  /**
   * @brief Target content type header buffer size
   */
  uint16_t contentTypeSize;
} WalterModemHttpContext;

#endif
#pragma endregion
#pragma region STRUCTS PROTO MQTT
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief This strucure represents an incoming MQTT message.
 */
typedef struct {
  /**
   * @brief Message ID (0xffff means unknown, in case of QoS 0).
   */
  uint16_t messageId;

  /**
   * @brief The Quality-of-Service (QoS) level.
   */
  uint8_t qos;

  /**
   * @brief The length of the message.
   */
  uint16_t length;

  /**
   * @brief Contains the status return code received from the modem.
   */
  WMMQTTConnRC mqttStatus;
} WalterModemMqttResponse;

/**
 * @brief This strucure represents an incoming MQTT message.
 */
typedef struct {
  /**
   * @brief Message ID (0xffff means unknown, in case of QoS 0).
   */
  uint16_t messageId = 0;

  /**
   * @brief The Quality-of-Service (QoS) level.
   */
  uint8_t qos;

  /**
   * @brief The MQTT topic.
   */
  char topic[WALTER_MODEM_MQTT_TOPIC_BUF_SIZE] = { 0 };

  /**
   * @brief The length of the message.
   */
  uint16_t length;

  /**
   * @brief Is this ring free for usage.
   */
  bool free = true;
} WalterModemMQTTRing;

typedef struct {
  /**
   * @brief Whether the topic is unused. Initialized in WalterModem::begin().
   */
  bool free;

  /**
   * @brief Qos ofr the subscription.
   */
  uint8_t qos = 0;

  /**
   * @brief mqtt topic
   */
  char topic[WALTER_MODEM_MQTT_TOPIC_BUF_SIZE] = { 0 };
} WalterModemMqttTopic;

#endif
#pragma endregion
#pragma region STRUCTS PROTO SOCKETS
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

/**
 * @brief This structure represents a socket.
 *
 * Defaults that are not zero are set by WalterModem::_socketReset() rather than by member
 * initializers, which would store the whole socket set in the firmware image.
 */
typedef struct {
  /**
   * @brief The state of the socket (in its lifecycle).
   */
  WalterModemSocketState state = WALTER_MODEM_SOCKET_STATE_FREE;

  /**
   * @brief PDP context id to use, 1 by default.
   */
  int pdpContextId;

  /**
   * @brief The socket identifier, 1 by default and assigned when the socket is reserved.
   */
  int id;

  /**
   * @brief Maximum transmission unit used by the TCP/UDP/IP stack, 300 by default.
   */
  uint16_t mtu;

  /**
   * @brief The socket exchange timeout in seconds. When no data is exchanged within the timeout
   * the socket is automatically closed. When this is set to 0 the timeout is disabled. The
   * maximum exchange timeout is 65535 seconds. 90 by default.
   */
  uint16_t exchangeTimeout;

  /**
   * @brief The connection timeout in seconds. When a connection to the remote host could not be
   * established within the given timeout an error will be generated. When this is set to 0 the
   * timeout is disabled. The maximum connection timeout is 120 seconds. 60 by default.
   */
  uint16_t connTimeout;

  /**
   * @brief The number of milliseconds after which the transmit buffer is effectively transmitted.
   * The maximum delay is 25500 milliseconds. 5000 by default.
   */
  uint16_t sendDelayMs;

  /**
   * @brief The protocol to use, UDP by default.
   */
  WalterModemSocketProto protocol;

  /**
   * @brief How to handle data from other hosts than the remote host and port that the socket is
   * configured for. This is only applicable when this is an UDP socket.
   */
  WalterModemSocketAcceptAnyRemote acceptAnyRemote = WALTER_MODEM_ACCEPT_ANY_REMOTE_DISABLED;

  /**
   * @brief The IPv4 or IPv6 address of the remote host or a hostname in which case a DNS query
   * will be executed in the background.
   */
  char remoteHost[WALTER_MODEM_HOSTNAME_BUF_SIZE] = { 0 };

  /**
   * @brief The remote port to connect to.
   */
  uint16_t remotePort = 0;

  /**
   * @brief In case of UDP this is the local port number to which the remote host can send an
   * answer.
   */
  uint16_t localPort = 0;
} WalterModemSocket;

/**
 * @brief This structure represents a socket response.
 */
typedef struct {
  /**
   * @brief The socket identifier.
   */
  int socketId;

  /**
   * @brief The number of bytes received.
   */
  uint16_t bytesReceived;
} WalterModemSocketResponse;

#endif
#pragma endregion
#pragma endregion // STRUCTS PROTO
#pragma region STRUCTS RESPONSE
/**
 * @brief This structure groups the RSRQ and RSRP signal quality parameters.
 */
typedef struct {
  /**
   * @brief The RSRQ in 10ths of dB.
   */
  int rsrq;

  /**
   * @brief The RSRP in dBm.
   */
  int rsrp;
} WalterModemSignalQuality;

/**
 * @brief This structure groups all possible cell monitoring response values.
 */
typedef struct {
  /**
   * @brief Name of the network operator.
   */
  char netName[WALTER_MODEM_OPERATOR_MAX_SIZE];

  /**
   * @brief Mobile country code.
   */
  uint16_t cc;

  /**
   * @brief Mobile network operator code.
   */
  uint16_t nc;

  /**
   * @brief Reference Signal Received Power.
   */
  float rsrp;

  /**
   * @brief Carrier to Interference-plus-Noise Ratio.
   */
  float cinr;

  /**
   * @brief Reference Signal Received Quality.
   */
  float rsrq;

  /**
   * @brief Tracking Area Code.
   */
  uint16_t tac;

  /**
   * @brief Physical Cell ID.
   */
  uint16_t pci;

  /**
   * @brief E-UTRA Assigned Radio Channel.
   */
  uint16_t earfcn;

  /**
   * @brief Received signal strength in dBm.
   */
  float rssi;

  /**
   * @brief DRX cycle in number of radio frames (1 frame = 10 ms).
   */
  uint16_t paging;

  /**
   * @brief 28-bit E-UTRAN Cell Identity.
   */
  uint32_t cid;

  /**
   * @brief Band number.
   */
  uint8_t band;

  /**
   * @brief Downlink bandwidth in kHz.
   */
  uint16_t bw;

  /**
   * @brief Coverage Enhancement level.
   */
  uint8_t ceLevel;
} WalterModemCellInformation;

#pragma endregion // STRUCTS RESPONSE
#pragma region STRUCTS EVENTS

struct WMNetworkEventData {
  union {
    struct {
      WalterModemNetworkRegState state;
      char lac[16];
      char ci[16];
      uint8_t act;
      char activeTime[16];
      char periodicTau[16];
      bool hasPsmInfo;
    } cereg;
    struct {
      uint8_t actType;
      char requestedEdrx[16];
      char nwProvidedEdrx[16];
      char pagingTimeWindow[16];
    } edrx;
  };
};

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

struct WMGNSSEventData {
  WMGNSSFixEvent gnssfix;
  WMGNSSAssistanceType assistance;
};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

struct WMSocketEventData {
  uint8_t conn_id;
  WMURCSocketConnRC rc;

  /**
   * @brief For a ring event, the number of bytes waiting to be read with socketReceive. In the
   * data view ring mode, the number of received bytes in data instead.
   */
  uint16_t data_len;

  /**
   * @brief The received bytes of a ring event in the data view ring mode.
   */
  uint8_t data[1500];
};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

struct WMHTTPEventData {
  uint8_t profile_id;
  uint8_t rc;
  uint16_t status;
  char content_type[64];
  uint16_t data_len;
};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

struct WMCoAPEventData {
  uint8_t profile_id;
  uint16_t msg_id;
  bool req_rsp;
  uint8_t type;
  uint16_t rsp_code;
  uint16_t data_len;
  char reason[16];
};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

struct WMMQTTEventData {
  WMMQTTConnRC rc;
  char topic[WALTER_MODEM_MQTT_TOPIC_BUF_SIZE];
  uint16_t msg_length;
  uint8_t qos;
  int mid;
};

#endif

struct WalterModemTempData {
  WalterModemTempMonitorMode mode;
  WalterModemTempStatus status;
  int8_t temperature;
};

struct WalterModemVoltageData {
  WalterModemVoltageMonitorMode mode;
  WalterModemVoltageStatus status;
  uint16_t voltage;
  uint16_t threshold;
  uint16_t period;
};

/**
 * @brief This structure represents an event.
 */
struct WalterModemEvent {
  WalterModemEventType type;
  int64_t timestamp;

  union {

    WalterModemTempData temperature;
    WalterModemVoltageData voltage;

    struct {
      WMNetworkEventType event;
      WMNetworkEventData data;
    } network;

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

    struct {
      WMGNSSEventType event;
      WMGNSSEventData data;
    } gnss;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

    struct {
      WMSocketEventType event;
      WMSocketEventData data;
    } socket;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

    struct {
      WMHTTPEventType event;
      WMHTTPEventData data;
    } http;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

    struct {
      WMCoAPEventType event;
      WMCoAPEventData data;
    } coap;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

    struct {
      WMMQTTEventType event;
      WMMQTTEventData data;
    } mqtt;

#endif
  };
};

/**
 * @brief Header of a network event handler.
 *
 * @param event The network state event.
 * @param data The network event data including state and PSM info.
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemNetworkEventHandler)(WMNetworkEventType event,
                                               const WMNetworkEventData* data, void* args);

/**
 * @brief Header of a system event handler.
 *
 * @param ev The type of system event.
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemSystemEventHandler)(WalterModemEventSystemType ev, void* args);

/**
 * @brief Header of a temperature event handler.
 *
 * @param data The temperature data including mode, status, and temperature.
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemTemperatureEventHandler)(const WalterModemTempData* data, void* args);

/**
 * @brief Header of a voltage event handler.
 *
 * @param data The voltage data including mode, status, voltage, threshold, and period.
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemVoltageEventHandler)(const WalterModemVoltageData* data, void* args);

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

/**
 * @brief Header of a GNSS event handler.
 *
 * @param event The type of GNSS event
 * @param data The data associated with the event
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemGNSSEventHandler)(WMGNSSEventType event, const WMGNSSEventData* data,
                                            void* args);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

/**
 * @brief Header of an MQTT event handler
 *
 * This method is called after an MQTT URC is received.
 *
 * @param event The type of MQTT event
 * @param data The data associated with the event
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 *
 * @note URCs:
 *
 * +SQNSMQTTDISCONNECT:0,<rc>
 * +SQNSMQTTONCONNECT:0,<rc>
 * +SQNSMQTTONPUBLISH:0,<pmid>,<rc>
 * +SQNSMQTTONMESSAGE:0,<topic>,<msg_length>,<qos>,<mid>
 * +SQNSMQTTONSUBSCRIBE:0,<topic>,<rc>
 * +SQNSMQTTMEMORYFULL
 */
typedef void (*walterModemMQTTEventHandler)(WMMQTTEventType event, const WMMQTTEventData* data,
                                            void* args);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

/**
 * @brief Header of an HTTP event handler
 *
 * @param event The type of HTTP event
 * @param data The data associated with the event
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemHttpEventHandler)(WMHTTPEventType event, const WMHTTPEventData* data,
                                            void* args);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

/**
 * @brief Header of an CoAP event handler
 *
 * @param event The type of CoAP event
 * @param data The data associated with the event
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemCoAPEventHandler)(WMCoAPEventType event, const WMCoAPEventData* data,
                                            void* args);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

/**
 * @brief Header of an Socket event handler
 *
 * @param event The type of Socket event
 * @param data The data associated with the event
 * @param args Optional arguments set by the application layer.
 *
 * @return None.
 */
typedef void (*walterModemSocketEventHandler)(WMSocketEventType ev, const WMSocketEventData* data,
                                              void* args);

#endif

/**
 * @brief This structure represents an event handler and it's metadata.
 */
typedef struct {
  union {
    /**
     * @brief Pointer to the network event handler.
     */
    walterModemNetworkEventHandler netHandler;

    /**
     * @brief Pointer to the system event handler.
     */
    walterModemSystemEventHandler sysHandler;

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

    /**
     * @brief Pointer to the GNSS event handler.
     */
    walterModemGNSSEventHandler gnssHandler;
#endif

#if CONFIG_WALTER_MODEM_ENABLE_MQTT
    /**
     * @brief Pointer to the MQTT event handler.
     */
    walterModemMQTTEventHandler mqttHandler;
#endif

#if CONFIG_WALTER_MODEM_ENABLE_HTTP
    /**
     * @brief Pointer to the http event handler.
     */
    walterModemHttpEventHandler httpHandler;
#endif

#if CONFIG_WALTER_MODEM_ENABLE_COAP
    /**
     * @brief Pointer to the CoAP event handler.
     */
    walterModemCoAPEventHandler coapHandler;
#endif

#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS
    /**
     * @brief Pointer to the socket event handler.
     */
    walterModemSocketEventHandler socketHandler;
#endif

    /**
     * @brief Pointer to the temperature event handler.
     */
    walterModemTemperatureEventHandler tempHandler;

    /**
     * @brief Pointer to the voltage event handler.
     */
    walterModemVoltageEventHandler voltageHandler;
  };

  /**
   * @brief Pointer to arguments set by the application layer.
   */
  void* args = nullptr;
} WalterModemEventHandler;

#pragma endregion // STRUCTS EVENTS
#pragma region QUEUE_CMD_RSP_PROCESSING

/**
 * @brief This union groups the response data of all different commands.
 */
union WalterModemRspData {
  /**
   * @brief The operational state of the modem.
   */
  WalterModemOpState opState;

  /**
   * @brief The state of the SIM card.
   */
  WalterModemSIMState simState;

  /**
   * @brief The ICCID and/or eUICCID of the SIM card.
   */
  WalterModemSIMCardID simCardID;

  /**
   * @brief The 0-terminated string representation of the active IMSI.
   */
  char imsi[16];

  /**
   * @brief The CME error received from the modem.
   */
  WalterModemCMEError cmeError;

  /**
   * @brief The ID of a PDP context.
   */
  int pdpCtxId;

  /**
   * @brief The radio access technology.
   */
  WalterModemRAT rat;

  /**
   * @brief The RSSI of the signal in dBm.
   */
  int rssi;

  /**
   * @brief The current signal quality.
   */
  WalterModemSignalQuality signalQuality;

  /**
   * @brief Current cell information data
   */
  WalterModemCellInformation cellInformation;

  /**
   * @brief The band selection configuration set.
   */
  WalterModemBandSelectionConfigSet bandSelCfgSet;

  /**
   * @brief The list of addresses of a cert
   */
  WalterModemPDPAddressList pdpAddressList;

  /**
   * @brief The ID of a socket.
   */
  int profileId;

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

  /**
   * @brief The GNSS assistance data statuses.
   */
  WMGNSSAssistance gnssAssistance[WALTER_MODEM_GNSS_ASSISTANCE_TYPE_COUNT];

#endif

  WalterModemClockInfo clock;

  /**
   * @brief The modem identity.
   */
  WalterModemIdentity identity;

#if CONFIG_WALTER_MODEM_ENABLE_HTTP

  /**
   * @brief HTTP response
   */
  WalterModemHttpResponse httpResponse;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

  /**
   * @brief CoAP response
   */
  WalterModemCoapResponse coapResponse;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

  /**
   * @brief MQTT response
   */
  WalterModemMqttResponse mqttResponse;

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

  /**
   * @brief Sockets response
   */
  WalterModemSocketResponse socketResponse;

#endif

  /**
   * @brief Temperature data
   */
  WalterModemTempData temperature;

  /**
   * @brief Voltage data
   */
  WalterModemVoltageData voltage;
};

/**
 * @brief This structure represents a response to a command.
 */
typedef struct {
  /**
   * @brief The result of the executed command.
   */
  WalterModemState result = WALTER_MODEM_STATE_OK;

  /**
   * @brief The type of response
   */
  WalterModemRspDataType type = WALTER_MODEM_RSP_DATA_TYPE_NO_DATA;

  /**
   * @brief The parsed response data based on the type of response.
   */
  union WalterModemRspData data;
} WalterModemRsp;

#pragma endregion

/**
 * @brief The callback header used when this library is used asynchronously.
 */
typedef void (*walterModemCb)(const WalterModemRsp* rsp, void* args);

/**
 * @brief This structure groups a mutex and condition variable used to implement
 * the blocking version of the API.
 */
typedef struct {
  /**
   * @brief The condition variable.
   */
  std::condition_variable cond;

  /**
   * @brief The mutex which protects the shared object.
   */
  std::mutex mutex;
} WalterModemCmdLock;

/**
 * @brief This structure represents a buffer from the pool.
 */
typedef struct {
  /**
   * @brief Pointer to the data in the buffer.
   */
  uint8_t data[WALTER_MODEM_AT_BUFFER_SIZE] = { 0 };

  /**
   * @brief The number of actual data bytes in the buffer.
   */
  uint16_t size = 0;

  /**
   * @brief This volatile flag is set to true when the buffer is currently
   * not in use and can be used to store the next response in.
   * Initialized in WalterModem::begin().
   */
  volatile bool free;
} WalterModemBuffer;

/**
 * @brief This structure represents an AT command to be added to the command queue.
 */
typedef struct sWalterModemCmd {
  /**
   * @brief The current state of the command.
   */
  WalterModemCmdState state = WALTER_MODEM_CMD_STATE_FREE;

  /**
   * @brief The type of AT command.
   */
  WalterModemCmdType type = WALTER_MODEM_CMD_TYPE_TX_WAIT;

  /**
   * @brief The AT command without the trailing \r\n.
   */
  const char* atCmd[WALTER_MODEM_COMMAND_MAX_ELEMS + 1] = { NULL };

  /**
   * @brief Pointer to the payload buffer for commands which expect a payload.
   *
   * @note Need WALTER_MODEM_CMD_TYPE_DATA_TX_WAIT
   */
  uint8_t* payload;

  /**
   * @brief The number of bytes in the payload buffer.
   */
  uint16_t payloadSize;

  /**
   * @brief The expected command response starting string.
   */
  const char* atRsp = NULL;

  /**
   * @brief The length of the response starting string.
   */
  size_t atRspLen = 0;

  /**
   * @brief The maximum number of attempts to execute the command.
   */
  uint8_t maxAttempts = WALTER_MODEM_DEFAULT_CMD_ATTEMPTS;

  /**
   * @brief The current attempt number.
   */
  uint8_t attempt = 0;

  /**
   * @brief The time on which the current attempt was started.
   */
  TickType_t attemptStart = 0;

  /**
   * @brief The time to wait for the modem's reply, per attempt.
   */
  TickType_t timeout = 0;

  /**
   * @brief A lock and condition variable used to implement the blocking API.
   */
  WalterModemCmdLock cmdLock = {};

  /**
   * @brief The user callback function or NULL when using blocking API.
   */
  walterModemCb userCb = NULL;

  /**
   * @brief Arguments for the user callback function.
   */
  void* userCbArgs = NULL;

  /**
   * @brief Optional temporary buffer (from the pool) used for non-static
   * string parameters
   */
  WalterModemBuffer* stringsBuffer = NULL;

  /**
   * @brief Memory used to save response data in. When the user doesn't pass a response object (in
   * case the blocking API is used). The rsp pointer will point to this memory.
   */
  WalterModemRsp rspMem;

  /**
   * @brief Pointer to the response object to store the command results in.
   */
  WalterModemRsp* rsp;

  /**
   * @brief Pointer to a function which is called before the command user callback is called. This
   * pointer is used to manage internal library state.
   */
  void (*completeHandler)(struct sWalterModemCmd* cmd, WalterModemState result) = NULL;

  /**
   * @brief Pointer to an argument used by the completeHandler.
   */
  void* completeHandlerArg = NULL;
} WalterModemCmd;

/**
 * @brief This structure groups commands which makes it easy to implement simple finite state
 * machines to perform actions that require more than 1 AT command.
 */
typedef struct {
  /**
   * @brief A lock and condition variable used to implement the blocking API.
   */
  WalterModemCmdLock cmdLock = {};

  /**
   * @brief The user callback function or NULL when using blocking API.
   */
  walterModemCb userCb = NULL;

  /**
   * @brief Arguments for the user callback function.
   */
  void* userCbArgs = NULL;

  /**
   * @brief Memory used to save response data in. When the user doesn't pass a response object (in
   * case the blocking API is used). The rsp pointer will point to this memory.
   */
  WalterModemRsp rspMem;

  /**
   * @brief Pointer to the response object to store the command results in.
   */
  WalterModemRsp* rsp;
} WalterModemCmdFsm;

/**
 * @brief The payload of a ring in the data view ring mode. It arrives on the URC line itself, so
 * no command owns it: the RX task stores it in a pool buffer that travels with the ring line.
 */
typedef struct {
  /**
   * @brief The number of payload bytes still to be received.
   */
  size_t remaining = 0;

  /**
   * @brief The pool buffer the payload is stored in, NULL when none was free.
   */
  WalterModemBuffer* buf = NULL;

  /**
   * @brief The pool buffer holding the ring line, which takes buf along when it is queued.
   */
  WalterModemBuffer* hdrBuf = NULL;
} WalterModemRingPayload;

/**
 * @brief The destination of a received payload. The RX task streams payload bytes straight into
 * the buffer of the command that requested them, instead of into a pool buffer.
 */
typedef struct {
  /**
   * @brief The caller's buffer (cmd->payload), or NULL to discard the payload.
   */
  uint8_t* buf = NULL;

  /**
   * @brief The capacity of buf (cmd->payloadSize).
   */
  size_t size = 0;

  /**
   * @brief The number of bytes stored in buf.
   */
  size_t written = 0;

  /**
   * @brief The number of bytes that did not fit in buf.
   */
  size_t dropped = 0;

  /**
   * @brief The command the sink was armed for. Blocks arming twice for the same transmission.
   */
  WalterModemCmd* owner = NULL;

  /**
   * @brief The pool buffer that holds the payload header, used to log the payload in place.
   */
  WalterModemBuffer* hdrBuf = NULL;

  /**
   * @brief The offset in hdrBuf at which the payload was cut out.
   */
  uint16_t hdrAt = 0;
} WalterModemPayloadSink;

/**
 * @brief This structure groups the AT parser's working data.
 */
typedef struct {
  /**
   * @brief The FSM state the parser currently is in.
   */
  WalterModemRspParserState state = WALTER_MODEM_RSP_PARSER_START_CR;

  /**
   * @brief The buffer currently used by the parser.
   */
  WalterModemBuffer* buf = NULL;

  /**
   * @brief In raw data chunk parser state, we remember nr expected bytes
   */
  size_t rawChunkSize = 0;

  /**
   * @brief The destination of the payload currently being received.
   */
  WalterModemPayloadSink sink = {};

  /**
   * @brief The payload of the ring currently being received.
   */
  WalterModemRingPayload ring = {};
} walter_modem_at_parser_data_t;

/**
 * @brief This structure represents an item in the task queue.
 */
typedef struct {
  /**
   * @brief Pointer to an AT response or NULL when this is an AT command.
   */
  WalterModemBuffer* rsp = NULL;

  /**
   * @brief The AT command pointer in case rsp is NULL.
   */
  WalterModemCmd* cmd = NULL;

  /**
   * @brief The payload that arrived on the rsp line itself, or NULL.
   */
  WalterModemBuffer* payload = NULL;
} walter_modem_cmd_queue_t;

/**
 * @brief This structure represents the task queue. This is the queue which contains both incoming
 * modem data and AT commands to be sent to the modem. This queue is used to synchronize between the
 * modem receive task and the API (which may be called by one or more tasks).
 */
typedef struct {
  /**
   * @brief The queue handle.
   */
  QueueHandle_t handle;

  /**
   * @brief The memory handle.
   */
  StaticQueue_t memHandle;

  /**
   * @brief The statically allocated queue memory.
   */
  uint8_t mem[WALTER_MODEM_CMD_QUEUE_SIZE] = { 0 };
} walter_modem_cmd_processing_task_t;

typedef struct {
  /**
   * @brief The queue handle.
   */
  QueueHandle_t handle;

  /**
   * @brief The memory handle.
   */
  StaticQueue_t memHandle;

  /**
   * @brief The statically allocated queue memory.
   */
  uint8_t mem[WALTER_MODEM_EVENT_QUEUE_MAX_ITEMS * sizeof(WalterModemEvent)] = { 0 };
} walter_modem_event_processing_task_t;

/**
 * @brief This structure represents the command queue. This queue is used inside the libraries
 * processing task to manage incoming and pending commands.
 */
typedef struct {
  /**
   * @brief The FiFo command queue.
   */
  WalterModemCmd* queue[WALTER_MODEM_CMD_QUEUE_MAX_ITEMS] = { NULL };

  /**
   * @brief Index of the outgoing queue item.
   */
  uint8_t outIdx = 0;

  /**
   * @brief Index of the ingoing queue item.
   */
  uint8_t inIdx = 0;
} walter_modem_cmd_processing_queue_t;

#pragma endregion
#pragma region STRUCTS MOTA_STP
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

/**
 * @brief This structure represents a Sequans STP request packet.
 */
struct WalterModemStpRequest {
  uint32_t signature;
  uint8_t operation;
  uint8_t sessionId;
  uint16_t payloadLength;
  uint32_t transactionId;
  uint16_t headerCrc16;
  uint16_t payloadCrc16;
};

/**
 * @brief This structure represents a Sequans STP session open packet.
 */
struct WalterModemStpResponseSessionOpen {
  uint8_t success;
  uint8_t version;
  uint16_t maxTransferSize;
};

/**
 * @brief This structure represents a Sequans STP transfer block command.
 */
struct WalterModemStpRequestTransferBlockCmd {
  uint16_t blockSize;
};

/**
 * @brief This structure represents a Sequans STP transfer block response.
 */
struct WalterModemStpResponseTransferBlock {
  uint16_t residue;
};

#endif
#pragma endregion
#pragma endregion // STRUCTS
#pragma region CLASS
/**
 * @brief The WalterModem class allows you to use the Sequans Monarch 2 modem and positioning
 * functionality.
 */
#if CONFIG_BLUECHERRY_ENABLE
class WalterBlueCherry;
#endif

class WalterModem
{
#if CONFIG_BLUECHERRY_ENABLE
  /* BlueCherry is layered on top of the modem driver rather than part of it, but it reaches for
   * three things the public API does not expose: socket reservation, socket lookup and the TLS
   * credential presence check. It also shares the firmware staging buffer with the modem firmware
   * upgrade paths. */
  friend class WalterBlueCherry;
#endif

#pragma region CLASS PRIVATE
private:
#pragma region CLASS PRIVATE VARIABLES
  /**
   * @brief This flag is set to true when the modem is initialized.
   */
  static inline bool _initialized = false;

  /**
   * @brief boolean for when we are doing a hardware reset.
   */
  static inline bool _hardwareReset = false;

  /**
   * @brief boolean for when we are doing a hardware reset.
   */
  static inline bool _receivingPayload = false;

  static inline bool _foundCRLF = false;

  static inline size_t currentCRLF = 0;

  static inline size_t _receivedPayloadSize = 0;

  /**
   * @brief We remember the configured watchdog timeout.
   */
  static inline uint16_t _watchdogTimeout = false;

#ifdef ARDUINO

  /**
   * @brief The hardware serial peripheral used to talk to the modem.
   */
  static inline HardwareSerial* _uart = NULL;

#else

  /**
   * @brief The number of the hardware UART used by the modem.
   */
  static inline uart_port_t _uartNo = uart_port_t::UART_NUM_1;

  /**
   * @brief The modem UART receive task stack memory.
   */
  static inline StackType_t _rxTaskStack[WALTER_MODEM_CMD_TASK_STACK_SIZE];

  /**
   * @brief The modem UART receive task memory.
   */
  static inline StaticTask_t _rxTaskBuf;

#endif

  /**
   * @brief The pool of buffers used by the parser, command strings and responses
   */
  static inline WalterModemBuffer _bufferPool[WALTER_MODEM_BUFFER_POOL_SIZE] = {};

  /**
   * @brief The queue used by the processing task.
   */
  static inline walter_modem_cmd_processing_task_t _taskQueue = {};

  /**
   * @brief The queue used to store URC events in.
   */
  static inline walter_modem_event_processing_task_t _eventQueue = {};

  /**
   * @brief The queue used to store pending tasks in.
   */
  static inline walter_modem_cmd_processing_queue_t _cmdQueue = {};

  /**
   * @brief The current command being processed.
   */
  static inline WalterModemCmd* _curCmd = NULL;

  /**
   * @brief The set with PDP contexts.
   */
  static inline walter_modem_pdp_context_t _pdpCtxSet[WALTER_MODEM_MAX_PDP_CTXTS] = {};

#if CONFIG_WALTER_MODEM_ENABLE_MQTT

  /**
   * @brief MQTT subscribed topics
   */
  static inline WalterModemMqttTopic _mqttTopics[WALTER_MODEM_MQTT_MAX_TOPICS];

  /**
   * @brief The topic that is currently in use for the completeHandler.
   */
  static inline WalterModemMqttTopic* _currentTopic = NULL;

  /**
   * @brief The latest MQTT status code received from the modem.
   */
  static inline WMMQTTConnRC _mqttStatus = WALTER_MODEM_MQTT_SUCCESS;

#endif

  /**
   * @brief The task in which AT commands and responses are handled.
   */
  static inline TaskHandle_t _queueTask;

  /**
   * @brief Handle used to manage the queue processing task stack.
   */
  static inline StaticTask_t _queueTaskBuf;

  /**
   * @brief The statically allocated queue processing task stack memory.
   */
  static inline StackType_t _queueTaskStack[WALTER_MODEM_CMD_TASK_STACK_SIZE];

  /**
   * @brief The data of the AT parser.
   */
  static inline walter_modem_at_parser_data_t _parserData = {};

  /**
   * @brief Guards the payload sink, which the RX task writes into caller memory while the command
   * task can finish or retransmit the owning command.
   */
  static inline portMUX_TYPE _sinkLock = portMUX_INITIALIZER_UNLOCKED;

  /**
   * @brief The memory pool to save pending commands in.
   */
  static inline WalterModemCmd _cmdPool[WALTER_MODEM_CMD_QUEUE_MAX_ITEMS] = {};

  /**
   * @brief The current operational state of the modem.
   */
  static inline WalterModemOpState _opState = WALTER_MODEM_OPSTATE_MINIMUM;

  /**
   * @brief The current network registration state of the modem.
   */
  static inline WalterModemNetworkRegState _regState = WALTER_MODEM_NETWORK_REG_NOT_SEARCHING;

  /**
   * @brief Whether the last +CEREG reported an attached network.
   *
   * False until one says otherwise: nothing is attached before the radio has been brought up, and
   * a deep sleep wake asks the modem outright rather than assume its own zeroed RAM.
   */
  static inline bool _networkAttached = false;

  /**
   * @brief The current type of Radio Access Technology in use.
   */
  static inline WalterModemRAT _ratType = WALTER_MODEM_RAT_UNKNOWN;

  /**
   * @brief The modem firmware revision as reported by ATI1 in begin, e.g. "LR8.2.1.0-61488".
   *
   * Empty when the modem could not be asked.
   */
  static inline char _modemFirmwareVersion[32] = {};

  /**
   * @brief The PIN code when required for the installed SIM or NULL when no PIN code is used.
   */
  static inline const char* _simPIN = NULL;

  /**
   * @brief The chosen network selection mode.
   */
  static inline WalterModemNetworkSelMode _networkSelMode = WALTER_MODEM_NETWORK_SEL_MODE_AUTOMATIC;

  /**
   * @brief An operator to use, this is ignored when automatic operator selection is used.
   */
  static inline WalterModemOperator _operator = {};

  /**
   * @brief The task in which events are processed.
   */
  static inline TaskHandle_t _EventTask;

  /**
   * @brief Handle used to manage the event processing task stack.
   */
  static inline StaticTask_t _eventTaskBuf;

  /**
   * @brief The statically allocated event processing task stack memory.
   */
  static inline StackType_t _eventTaskStack[WALTER_MODEM_EVENT_TASK_STACK_SIZE];

#pragma region CLASS PRIVATE CONTEXTS

  /**
   * @brief The PDP context which is currently in use by the library or NULL when no PDP
   * context is in use. In use doesn't mean that the context is activated yet it is just a
   * pointer to the PDP context which was last used by any of the functions that work with a
   * PDP context.
   */
  static inline walter_modem_pdp_context_t* _pdpCtx = NULL;

#if CONFIG_WALTER_MODEM_ENABLE_COAP

  /**
   * @brief The set with CoAP contexts.
   */
  static inline WalterModemCoapContext _coapContextSet[WALTER_MODEM_MAX_COAP_PROFILES] = {};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

  /**
   * @brief The set with HTTP contexts.
   */
  static inline WalterModemHttpContext _httpContextSet[WALTER_MODEM_MAX_HTTP_PROFILES] = {};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

  /**
   * @brief The set with sockets.
   */
  static inline WalterModemSocket _socketSet[WALTER_MODEM_MAX_SOCKETS] = {};

#endif
#if CONFIG_WALTER_MODEM_ENABLE_GNSS

  /**
   * @brief The GNSS fix which is currently being processed.
   */
  static inline WMGNSSFixEvent _GNSSfix = {};

#endif
#pragma endregion
#pragma region CLASS PRIVATE MOTA
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  /*
   * @brief FAT partition mount handle (used for modem firmware upgrade)
   */
  static inline wl_handle_t _wl_handle = WL_INVALID_HANDLE;

  /*
   * @brief Current modem firmware file handle in the FAT partition
   */
  static inline FILE* _mota_file_ptr = NULL;

  /**
   * @brief Flag to interrupt the rx interrupt handler during MOTA updates where we want to
   * read the raw UART data directly.
   */
  static inline bool _rxHandlerInterrupted = false;

#endif
#pragma endregion

  /**
   * @brief Array to keep track of external event handlers.
   */
  static inline WalterModemEventHandler _eventHandlers[WALTER_MODEM_EVENT_TYPE_COUNT] = {};

#pragma endregion
#pragma region CLASS PRIVATE METHODS
#pragma region CLASS PRIVATE METHODS EVENTS

  /**
   * @brief The task that processes URC and other events and passes them to the application handler.
   *
   * @param args A NULL pointer.
   */
  static void _eventProcessingTask(void* args);

  /**
   * @brief Check the execution time of an application layer event handler.
   *
   * This function will check the execution time of an event handler given the start time of
   * the event.
   *
   * @param start The event start time.
   *
   * @return None.
   */
  static void _checkEventDuration(const std::chrono::time_point<std::chrono::steady_clock>& start);

  /**
   * @brief Dispatch an event.
   *
   * This function will try to call a URC event handler. When no such handler is installed
   * this function is a no-op.
   *
   * @param ev The URC event.
   *
   * @return None.
   */
  static void _dispatchEvent(WalterModemEvent* ev);

#pragma endregion // CLASS PRIVATE METHODS EVENTS
#pragma region CLASS PRIVATE METHODS SLEEP

  /**
   * @brief Save context data in RTC memory before ESP deep sleep.
   *
   * This function will save the necessary state and context sets in RTC memory to keep this
   * information saved during ESP deep sleep.
   *
   * @return None.
   */
  static void _sleepPrepare();

  /**
   * @brief Load context data from RTC memory after ESP deep sleep.
   *
   * This function will load the saved state and context sets from RTC memory to restore the
   * contexts after ESP deep sleep.
   *
   * @return None.
   */
  static void _sleepWakeup();

#pragma endregion // CLASS PRIVATE METHODS SLEEP
#pragma region CLASS PRIVATE METHODS MODEM_UPGRADE
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  /**
   * @brief Helper to boot modem to recovery modem and start upgrade.
   *
   * @return The modem's maximum block size, or 0 when the STP session did not open.
   */
  static uint16_t _modemFirmwareUpgradeStart(void);

  /**
   * @brief Helper to boot modem into new firmware after upgrade.
   *
   * @param success True when the update finished successfully.
   *
   * @return None.
   */
  static void _modemFirmwareUpgradeFinish(bool success);

  /**
   * @brief Helper to transfer a chunk of the modem firmware to modem during MOTA update.
   *
   * @param block The bytes to send, borrowed from BlueCherry's staging buffer.
   * @param blockSize The size of the block in bytes.
   * @param transactionId The transaction id.
   *
   * @return None.
   */
  static void _modemFirmwareUpgradeBlock(uint8_t* block, size_t blockSize, uint32_t transactionId);

#endif
#pragma endregion
#pragma region CLASS PRIVATE METHODS UART

  /**
   * @brief Helper to abstract away UART RX difference between the IDF and Arduino.
   *
   * @param buf The buffer to read the received bytes in.
   * @param readSize The number of bytes to read.
   * @param tryHard When true the function will block until the number of required bytes
   * are received from the modem.
   */
  static size_t _uartRead(uint8_t* buf, int readSize, bool tryHard = false);

  /**
   * @brief Helper to abstract away UART TX difference between the IDF and Arduino.
   *
   * @param buf The buffer to send over the UART.
   * @param writeSize The number of bytes in the buffer to send.
   *
   * @return The actual number of bytes written to the UART.
   */
  static size_t _uartWrite(uint8_t* buf, int writeSize);

  /**
   * @brief Helper function to calculate the Sequans STP protocol CRC.
   *
   * @param input The input buffer.
   * @param length The number of valid bytes in the input buffer.
   *
   * @return The resulting checksum.
   */
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  static uint16_t _calculateStpCrc16(const void* input, size_t length);

#endif

#pragma endregion
#pragma region CLASS PRIVATE METHODS CMD_POOL_QUEUE

  /**
   * @brief Get a command from the command pool.
   *
   * This function will get a command from the command pool if there is still space.
   *
   * @return Pointer to the command or NULL when no more free spaces are available.
   */
  static WalterModemCmd* _cmdPoolGet();

  /**
   * @brief Pop the last item off the command queue.
   *
   * This function will return the first inserted item on the queue and remove it. When the
   * queue is empty this function will return NULL.
   *
   * @return Pointer to the command or NULL when the queue is empty.
   */
  static WalterModemCmd* _cmdQueuePop();

  /**
   * @brief Put a new item onto the queue.
   *
   * This function will add a new item on the queue.
   *
   * @param cmd The command to add to the queue.
   *
   * @return True on success, false when the queue is full.
   */
  static bool _cmdQueuePut(WalterModemCmd* cmd);

#pragma endregion
#pragma region CLASS PRIVATE METHODS PDP_CONTEXT

  /**
   * @brief Get a reference to the PDP context with the given id.
   *
   * This function will return a PDP context with the given id when it is in use, in all other
   * cases this function will return NULL.
   *
   * @param id The id of the PDP context or -1 to return the current class PDP context.
   *
   * @return Pointer to the PDP context with the given id or NULL.
   */
  static walter_modem_pdp_context_t* _pdpContextGet(int id = -1);

  /**
   * @brief Save the PDP context to RTC memory
   *
   * This function will copy the active PDP context set to RTC memory, so it can be preserved
   * during deep sleep.
   *
   * @param _pdpCtxSetRTC The PDP context set saved in RTC memory.
   *
   * @return None.
   */
  static void _saveRTCPdpContextSet(walter_modem_pdp_context_t* _pdpCtxSetRTC = NULL);

  /**
   * @brief Load the PDP context from RTC memory
   *
   * This function will fill in the WalterModem PDP context using the copy saved in RTC
   * memory, after waking up from deep sleep.
   *
   * @param _pdpCtxSetRTC The PDP context set saved in RTC memory.
   *
   * @return None.
   */
  static void _loadRTCPdpContextSet(walter_modem_pdp_context_t* _pdpCtxSetRTC = NULL);

  /**
   * @brief Return a PDP context to its defaults.
   *
   * @param ctx The PDP context to reset.
   *
   * @return None.
   */
  static void _pdpContextReset(walter_modem_pdp_context_t* ctx);

#pragma endregion
#pragma region CLASS PRIVATE METHODS PROTO SOCKETS
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

  /**
   * @brief Get a socket structure which is not in use.
   *
   * This function will search for a socket structure which can be used to create a new socket
   * with. The returned socket will automatically be assigned with a free socket identifier.
   *
   * @return Pointer to a socket which is not yet in use or NULL when all sockets are in use.
   */
  static WalterModemSocket* _socketReserve();

  /**
   * @brief Get a reference to a socket with the given id.
   *
   * This function will return a socket with the given id when it is in use, in all other
   * cases this function will return NULL.
   *
   * @param id The id of the socket or -1 to return the current class socket.
   *
   * @return Pointer to the socket with the given id or NULL.
   */
  static WalterModemSocket* _socketGet(int id = -1);

  /**
   * @brief Return a socket to its defaults.
   *
   * @param sock The socket to reset.
   *
   * @return None.
   */
  static void _socketReset(WalterModemSocket* sock);

  /**
   * @brief this function retrieves and updates all the socketStates
   *
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on success, false on error.
   */
  static bool _socketUpdateStates(uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion
#pragma region CLASS PRIVATE METHODS CMD_PROCESSING

  /**
   * @brief this function extracts the expected payloadSize.
   *
   * @return Size of the expected payload
   */
  static size_t _extractPayloadSize();

  /**
   * @brief Get a free buffer from the buffer pool.
   *
   * @return None.
   */
  static WalterModemBuffer* _getFreeBuffer(void);

  /**
   * @brief Append formatted text to a pool buffer used to build an AT command.
   *
   * Text that does not fit is truncated and logged, instead of overrunning the buffer.
   *
   * @param buf The pool buffer to append to.
   * @param fmt The printf style format string.
   *
   * @return None.
   */
  static void _bufPrintf(WalterModemBuffer* buf, const char* fmt, ...)
      __attribute__((format(printf, 2, 3)));

  /**
   * @brief Handle an AT data byte.
   *
   * This function is used by the AT data parser to add a databyte to the buffer currently in
   * use or to reserve a new buffer to add a byte to.
   *
   * @param data The data byte to handle.
   * @param raw Raw mode (do not scan for ending \r)
   *
   * @return None.
   */
  static void _addATByteToBuffer(char data, bool raw);

  /**
   * @brief Handle an AT data byte.
   *
   * This function is used by the AT data parser to add a databyte to the buffer currently in
   * use or to reserve a new buffer to add a byte to.
   *
   * @param data The data byte to handle.
   * @param lenght The lenght of the data to add.
   *
   * @return None.
   */
  static void _addATBytesToBuffer(const char* data, size_t length);

  /**
   * @brief Write received payload bytes into the payload sink.
   *
   * Bytes that do not fit the sink are counted as dropped. A sink without a buffer discards.
   *
   * @param data The payload bytes.
   * @param length The number of payload bytes.
   *
   * @return None.
   */
  static void _addPayloadBytes(const char* data, size_t length);

  /**
   * @brief Point the payload sink at the buffer of the command that requested the payload.
   *
   * The sink only uses the command's buffer while it is the current command and has not received
   * its payload yet in the current transmission. Otherwise a header payload is discarded, and a
   * headerless payload is not recognised at all.
   *
   * @param cmd The receive command the payload belongs to, or NULL.
   * @param hdrAt The offset in the parser buffer at which the payload starts.
   * @param headerless True when the response carries no length, so the command's payloadSize is
   * the number of bytes to read.
   *
   * @return The number of payload bytes the command expects, 0 when the sink was not armed for it.
   */
  static size_t _armPayloadSink(WalterModemCmd* cmd, uint16_t hdrAt, bool headerless);

  /**
   * @brief Stop writing payload bytes into caller memory.
   *
   * @param owner The command that may not arm the sink again until it is retransmitted, or NULL.
   *
   * @return None.
   */
  static void _disarmPayloadSink(WalterModemCmd* owner);

  /**
   * @brief Find the end of a ring header that is followed by its payload,
   * "+SQNSRING: <connId>,<recData>,". The header may be split over the parser buffer and the
   * incoming bytes.
   *
   * @param data The incoming bytes, not yet in the parser buffer.
   * @param length The number of incoming bytes.
   * @param payloadLen Output, set to recData when the header is found.
   *
   * @return The number of incoming bytes up to and including the comma that opens the payload, 0
   * when the line is no such header or the header is not complete yet.
   */
  static size_t _ringHeaderEnd(const char* data, size_t length, size_t* payloadLen);

  /**
   * @brief Start receiving the payload of a ring whose header the parser buffer now holds.
   *
   * @param length The number of payload bytes the ring announced.
   *
   * @return None.
   */
  static void _armRingPayload(size_t length);

  /**
   * @brief Store received ring payload bytes. Bytes that do not fit are discarded.
   *
   * @param data The payload bytes.
   * @param length The number of payload bytes, at most the number still expected.
   *
   * @return None.
   */
  static void _addRingBytes(const char* data, size_t length);

  /**
   * @brief Discard the ring payload being received and release its buffer.
   *
   * @return None.
   */
  static void _dropRingPayload();

  /**
   * @brief Check whether the current command expects a response without a length header.
   *
   * @param cmd Optional output, set to the current command when it does.
   *
   * @return The marker that precedes the payload ("<<<" for HTTP, "" for MQTT), or NULL.
   */
  static const char* _headerlessMarker(WalterModemCmd** cmd);

  /**
   * @brief Recognise the payload of a response without a length header.
   *
   * The command's payloadSize is the number of bytes to read. The bytes already in the parser
   * buffer are moved into the sink, leaving the leading CRLF and the marker behind.
   *
   * @param cmd The receive command.
   * @param marker The marker that precedes the payload.
   * @param lead The length of the leading CRLF in the parser buffer (0 or 2).
   *
   * @return true if more payload bytes are expected, false otherwise.
   */
  static bool _expectingHeaderlessPayload(WalterModemCmd* cmd, const char* marker, size_t lead);

  /**
   * @brief Copy the currently received data buffer into the task queue.
   *
   * This function will copy the current modem receive buffer into the task queue. When the
   * buffer could not be placed in the queue it will be silently dropped.
   *
   * @return None.
   */
  static void _queueRxBuffer();

  /**
   * @brief Returns the position of the first CRLF character(s) in a buffer.
   *
   * This function searches the buffer for carriage return (`\r`) and/or line feed (`\n`)
   * characters. Its behavior depends on the `findWhole` parameter:
   *
   * - If `findWhole` is false:
   *     - Finds the first occurrence of either `\r` or `\n`.
   *     - Sets `pos` to the index of that first character (if provided).
   *     - Returns true only if a `\r\n` pair occurs consecutively starting at the first `\r`.
   *
   * - If `findWhole` is true:
   *     - Searches for the first full `\r\n` pair.
   *     - Sets `pos` to the index of the `\r` in that pair (if provided).
   *     - Returns true if a full `\r\n` pair is found, false otherwise.
   *
   * @param rx_data Pointer to the incoming data buffer.
   * @param len Number of bytes in the rx_data buffer.
   * @param findWhole Whether to search for the full "\r\n" pair (true) or just the first CR or LF
   * (false).
   * @param pos Optional pointer to store the position of the first found character or pair. Will be
   *            set to SIZE_MAX if nothing is found.
   *
   * @return true if a "\r\n" pair is found (according to the mode), false otherwise.
   */
  static bool _getCRLFPosition(const char* rx_data, size_t len, bool findWhole,
                               size_t* pos = nullptr);

  /**
   * @brief Checks if the current parser buffer contains a predefined end-of-payload marker.
   *
   * end-of-payload markers: "\r\nOK\r\n", "\r\nERROR\r\n", or "\r\n+CME ERROR: ".
   * If found, the payload is segmented, optional CRLF is stripped, the buffer is queued,
   * and any leftover marker bytes are added to a new buffer for further parsing.
   *
   * @return true if a complete payload was detected and handled; false otherwise.
   */
  static bool _checkPayloadComplete();

  /**
   * @brief Check the parser buffer for a message containing payload data.
   *
   * @return true if addintional payload data is expected based on the current buffer contents,
   * false otherwise.
   */
  static bool _expectingPayload();

  /**
   * @brief Parse incoming modem data.
   *
   * @param rx_data The incoming data buffer.
   * @param rx_len The number of bytes in the rx_data buffer.
   *
   * @return None.
   */
  static void _parseRxData(char* rx_data, size_t rx_len);

#ifdef ARDUINO

  /**
   * @brief Handle and parse modem RX data.
   *
   * This function is called when the modem placed data in the UART RX buffer. The context is
   * a vTask in the ESP32 Arduino core framework and not an ISR, therefore this function also
   * immediately parses the incoming data into a free pool buffer.
   *
   * @return None.
   */
  static void _handleRxData(void);

#else

  /**
   * @brief Handle and parse modem RX data.
   *
   * This function is called when the modem placed data in the UART RX buffer. The context is
   * a vTask in the ESP32 Arduino core framework and not an ISR, therefore this function also
   * immediately parses the incoming data into a free pool buffer.
   *
   * @param params Incoming params for this FreeRTOS task handler.
   *
   * @return None.
   */
  static void _handleRxData(void* params);

#endif

  /**
   * @brief This is the entrypoint of the queue processing task.
   *
   * The WalterModem library relies on a single task to handle both incoming data and outgoing
   * commands. This reduces context switching and allows a fully asynchronous (non-blocking)
   * aswell as a synchronous (blocking) API.
   *
   * @param args A NULL pointer.
   *
   * @return None.
   */

  static void _cmdProcessingTask(void* args);

#pragma endregion
#pragma region CLASS PRIVATE METHODS QUEUE_CMD_RSP_PROCESSING

  /**
   * @brief Add a command to the command queue.
   *
   * This function add a command to the task queue. This function will only fail when the
   * command queue is full. The command which is put onto the queue will automatically get the
   * WALTER_MODEM_CMD_STATE_NEW state. This function will never call any callbacks.
   *
   * @param atCmd NULL terminated array of command elements. The elements must stay available
   * until the command is complete. The array is only shallow copied.
   * @param atRsp The expected AT response.
   * @param rsp Pointer to the response used to save command results.
   * @param userCb Optional user callback.
   * @param userCbArgs Optional user callback arguments.
   * @param timeoutMs Milliseconds to wait for the modem's reply, per attempt.
   * @param completeHandler Optional complete handler function.
   * @param completeHandlerArg Optional argument for the complete handler.
   * @param type The type of queue AT command.
   * @param data Pointer to the data buffer to transmit.
   * @param dataSize The number of bytes in the data buffer.
   * @param stringsBuffer Optional pool buffer for remembering non-static string parameters.
   * @param maxAttempts The maximum number of retries for this command.
   *
   * @return Pointer to the command on success, NULL when no memory for the command was
   * available.
   */
  static WalterModemCmd* _queueModemCMD(
      const char* atCmd[WALTER_MODEM_COMMAND_MAX_ELEMS + 1], const char* atRsp, WalterModemRsp* rsp,
      walterModemCb userCb, void* userCbArgs, uint32_t timeoutMs,
      void (*completeHandler)(struct sWalterModemCmd* cmd, WalterModemState result) = NULL,
      void* completeHandlerArg = NULL, WalterModemCmdType type = WALTER_MODEM_CMD_TYPE_TX_WAIT,
      uint8_t* data = NULL, uint16_t dataSize = 0, WalterModemBuffer* stringsBuffer = NULL,
      uint8_t maxAttempts = WALTER_MODEM_DEFAULT_CMD_ATTEMPTS);

  /**
   * @brief Finish a queue command.
   *
   * This function will call the command user callback in case the async API is used. When the
   * blocking API is used, this function will notify the condition variable and unlock it.
   *
   * @param cmd The command to finish.
   * @param result The state to set the response result to. This will be set to OK when no
   * parameter is passed in.
   *
   * @return None.
   */
  static void _finishModemCMD(WalterModemCmd* cmd, WalterModemState result = WALTER_MODEM_STATE_OK);

  /**
   * @brief Block until the command task finishes a command of the blocking API.
   *
   * The calling task feeds the task watchdog while it waits, when it is subscribed to it: a slow
   * command can outlast the watchdog, and the command task bounds the wait with the command's
   * time-out.
   *
   * @param cmd The command to wait for.
   * @param lock The command's lock, held by the caller. It is released before returning.
   *
   * @return The result of the command.
   */
  static WalterModemState _awaitReply(WalterModemCmd* cmd, std::unique_lock<std::mutex>& lock);

  /**
   * @brief Process an AT command from the queue.
   *
   * This function is called in the queue processing task when an AT command destined for the
   * modem is received from the queue. This function will process the command by sending it to
   * the modem and marking it as pending.
   *
   * @param cmd The command to process.
   * @param queueError This flag is true when the command could not be added to the command
   * queue of the processing task.
   *
   * @return The number of ticks after which this function wants to be called again with the
   * command to process.
   */
  static TickType_t _processModemCMD(WalterModemCmd* cmd, bool queueError = false);

  /**
   * @brief Process an AT response from the queue.
   *
   * This function is called in the queue processing task when an AT response was received
   * from the modem. The function will process the response and notify blocked functions or
   * call the correct callbacks. This function will also release the response buffer back to
   * the buffer pool.
   *
   * @param cmd The pending command or NULL when no command is pending.
   * @param rsp The AT response.
   * @param payload The payload that arrived on the response line itself, or NULL. The caller
   * releases it.
   *
   * @return None.
   */
  static void _processModemRSP(WalterModemCmd* cmd, WalterModemBuffer* rsp,
                               WalterModemBuffer* payload);

#pragma endregion
#pragma region CLASS PRIVATE FIRMWARE TRANSFER STATE
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  /**
   * @brief The announced size of the modem firmware transfer in progress, in bytes.
   *
   * MOTA only - the ESP32 update keeps its own counters in WalterBlueCherry's op data.
   */
  static inline uint32_t _motaSize = 0;

  /**
   * @brief The number of bytes of the modem firmware transfer committed so far.
   */
  static inline uint32_t _motaProgress = 0;

#endif
#pragma endregion
#pragma region CLASS PRIVATE METHODS MOTA
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  /**
   * @brief Format and mount the 'ffat' partition in order to receive a modem firmware update.
   *
   * This function will try to format the first 'ffat' partition in order to prepare it for
   * receiving modem firmware. If the formatting was successful the function will mount the
   * partition.
   *
   * @return True on success, false on error.
   */
  static bool _motaFormatAndMount(void);

  /**
   * @brief Initialze a modem firmware update.
   *
   * This function will prepare the system to receive a modem firmware update by opening the
   * mota firmware file in FAT storage and saving the firmware file size.
   *
   * @param data The length of a modem mota as a 4-byte uint32 array.
   * @param len The data length, must be 4 to match uint32.
   *
   * @return True on success, false on error.
   */
  static bool _processMotaInitializeEvent(uint8_t* data, uint16_t len);

  /**
   * @brief Process an incoming modem firmware chunk.
   *
   * This function handles an incoming modem firmware chunk. The chunk is written to the FAT
   * partition.
   *
   * @param data The raw firmware data.
   * @param len The length of the data array.
   *
   * @return True on success, false on error.
   */
  static bool _processMotaChunkEvent(uint8_t* data, uint16_t len);

  /**
   * @brief Finish the reception of the new modem firmware.
   *
   * This function checks the validity of the received modem firmware and if it's valid the
   * firmware is uploaded to the modem.
   *
   * @return True on success, false on error.
   */
  static bool _processMotaFinishEvent(void);

#endif
#pragma endregion
#pragma region CLASS PRIVATE METHODS TLS
  /**
   * @brief Check if a key or certificate is present in modem's NVRAM.
   *
   * This function checks if a key or certificate is present on a specific slot index inside
   * the modem's NVRAM.
   *
   * @param isPrivateKey true to check for a private key, false to check for a certificate
   * @param slotIdx slot index within the modem NVRAM keystore
   *
   * @return True if present, false if not.
   */
  static bool _tlsIsCredentialPresent(bool isPrivateKey, uint8_t slotIdx);

  /**
   * @brief Read the modem firmware revision into _modemFirmwareVersion.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool _readModemFirmwareVersion();

  /**
   * @brief Check if the modem runs LR<major>.<minor>.<patch>.<build> or later.
   *
   * An unknown version counts as older.
   *
   * @param major The minimum major version.
   * @param minor The minimum minor version.
   * @param patch The minimum patch version.
   * @param build The minimum build version.
   *
   * @return True when the modem firmware is the given version or later.
   */
  static bool _modemFirmwareAtLeast(unsigned int major, unsigned int minor, unsigned int patch,
                                    unsigned int build);

  /**
   * @brief Check if the modem firmware runs TLS 1.3 reliably, which takes LR8.2.2.1 or later.
   *
   * @return True on LR8.2.2.1 or later.
   */
  static bool _modemTls13Stable();

  /**
   * @brief Calculate the Luhn checksum for a 14-digit IMEI.
   *
   * This function will return the Luhn checksum for a 14-digit IMEI number and return it as
   * an ASCII character.
   *
   * @param imei The 14-digit IMEI number
   *
   * @return The Luhn checksum as an ASCII character.
   */
  static char _getLuhnChecksum(const char* imei);
#pragma endregion

  /**
   * @brief Converts a given duration to encoded uint8_t according to the base_times.
   *
   * This function will encode a the given duration according to the base_times / mulipliers
   * for use in PSM.
   *
   * @warning This is an approximation based on the base_times array.
   *
   * @param base_times Pointer to an array containing the base times
   * @param base_times_len Length of the base_times array
   * @param duration_seconds The requested duration in seconds.
   * @param actual_duration_seconds Optional pointer in which the actual requested duration
   * can be saved.
   *
   * @return The duration encoded into the 3GPP standard format.
   */
  static uint8_t _convertDuration(const uint32_t* base_times, size_t base_times_len,
                                  uint32_t duration_seconds, uint32_t* actual_duration_seconds);

#pragma endregion // CLASS PRIVATE METHODS
#pragma endregion // CLASS PRIVATE
#pragma region CLASS PUBLIC

public:
#pragma region CLASS PUBLIC METHODS
  /**
   * @brief Upload key or certificate to modem NVRAM.
   *
   * This function uploads a key or certificate to the modem NVRAM. It is recommended to save
   * credentials in index 10-19 to avoid overwriting preinstalled certificates and
   * (if applicable) BlueCherry cloud platform credentials.
   *
   * @param isPrivateKey True if it's a private key, false if it's a certificate
   * @param slotIdx slot index within the modem NVRAM keystore
   * @param credential NULL-terminated string containing the PEM key/cert data
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True if succeeded, false if not.
   */
  static bool tlsWriteCredential(bool isPrivateKey, uint8_t slotIdx, const char* credential,
                                 uint32_t timeout_ms = WALTER_MODEM_CMD_NVM_WRITE_TIMEOUT_MS);

  /**
   * =============================================================================================
   * INITIALIZATION FUNCTIONS
   * =============================================================================================
   */

#ifdef ARDUINO

  /**
   * @brief Initialize the modem.
   *
   * This function will initialize the modem. This is the first function that needs to be
   * called before using the modem device. This function can only be called once, all
   * consecutive calls will be no-ops.
   *
   * @param uart The hardware serial used to talk to the modem.
   * @param watchdogTimeout Timeout in seconds before auto-reboot. If set to nonzero, you must
   * call tickleWatchdog before the timeout expires. This helps you guard against programming
   * errors, although it is still possible a part of your code never gets executed while
   * always tickling the watchdog in time. It also guards against bugs in the walter modem
   * library that would cause it to block for too long. A minimum timeout of 300 is enforced.
   * Note that a watchdog timer may be set in the compile options, triggered by a
   * starting idle task. This is usually sufficient for simple programs.
   *
   * @return True on success, false on error.
   */
  static bool begin(HardwareSerial* uart, uint16_t watchdogTimeout = 0);

#else

  /**
   * @brief Initialize the modem.
   *
   * This function will initialize the modem. This is the first function that needs to be
   * called before using the modem device. This function can only be called once, all
   * consecutive calls will be no-ops.
   *
   * @param uartNo The UART number of the hardware used to talk to the modem.
   * @param watchdogTimeout Timeout in seconds before auto-reboot. If set to nonzero, you must
   * call tickleWatchdog before the timeout expires. This helps you guard against programming
   * errors, although it is still possible a part of your code never gets executed while
   * always tickling the watchdog in time. It also guards against bugs in the walter modem
   * library that would cause it to block for too long. A minimum timeout of 300 is enforced.
   * Note that a watchdog timer may be set in the compile options, triggered by a
   * starting idle task. This is usually sufficient for simple programs.
   *
   * @return True on success, false on error.
   */
  static bool begin(uart_port_t uartNo, uint16_t watchdogTimeout = 0);

#endif

  /**
   * @brief Tickle watchdog
   *
   * This function will reset the watchdog timer. It must be called regularly and before the
   * configured timeout expires.
   *
   * @return None.
   */
  static void tickleWatchdog(void);

  /**
   * @brief Send an AT command.
   *
   * This function will send an AT command. The necessary carriage return and line feed will
   * be added to the given command.
   *
   * @param[in] at_cmd The AT command to send.
   * @param[in] at_cmd_rsp The expected AT command response, defaults to "OK".
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True when the expected response is received, false otherwise.
   */
  static bool sendCmd(const char* at_cmd, const char* at_cmd_rsp = "OK", WalterModemRsp* rsp = NULL,
                      walterModemCb cb = NULL, void* args = NULL,
                      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Software reset the modem and wait for it to reset, this is required when switching
   * from RAT (Radio Access Technology). The function will fail when the modem doesn't reset.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "+SYSSTART" response, false otherwise.
   */
  static bool softReset(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_BOOT_TIMEOUT_MS);

  /**
   * @brief Physically reset the modem and wait for it to start. All connections will be lost
   * when this function is called. The function will fail when the modem doesn't start after
   * the reset.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on a successfull reset, false otherwise.
   */
  static bool reset(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                    uint32_t timeout_ms = WALTER_MODEM_CMD_BOOT_TIMEOUT_MS);

  /**
   * @brief Check communication between the ESP32 and the modem.
   *
   * This function will send the 'AT' command and check if the modem answers 'OK'.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool checkComm(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Put Walter to deep or light sleep.
   *
   * This function will put Walter into deep sleep or light sleep for a given duration. The
   * typical power consumption in light sleep is 1mA and in deep sleep it is 9.5uA. This
   * function will have an immediate effect on the ESP32-S3 but the  modem can be delayed or
   * prevented to go to deep sleep.
   *
   * Deep sleep causes the ESP32 to restart program execution, the modem library therefore
   * saves state (such as PDP context and socket state in RTC memory). This also means that
   * any initialisation must be repeated after waking up from deep sleep. Deep sleep is
   * typically combined with PSM and/or eDRX.
   *
   * @param sleep_time_s The duration of the sleep in seconds.
   * @param is_light_sleep When set to true Walter will only go to light sleep.
   *
   * @return None.
   */
  static void sleep(uint32_t sleep_time_s = 0, bool is_light_sleep = false);

  /**
   * @brief Configure the CME error reports.
   *
   * This function will set the CME error reports type. By default the library will set the
   * error reports type to be enabled and numeric. If this setting is changed, the library may
   * not report errors correctly.
   *
   * @param[in] type The CME error reports type.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool configCMEErrorReports(
      WalterModemCMEErrorReportsType type = WALTER_MODEM_CME_ERROR_REPORTS_NUMERIC,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Configure the CEREG status reports.
   *
   * This function will set the CEREG status report type. By default the library will set the
   * CEREG status reports to be enabled with minimal operational info. If this setting is
   * changed, the library may not work correctly.
   *
   * @param type The CEREG status reports type.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  configCEREGReports(WalterModemCEREGReportsType type = WALTER_MODEM_CEREG_REPORTS_ENABLED,
                     WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                     uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the current signal quality.
   *
   * This function returns the current signal quality in dBm. The signal quality is in the
   * range [-113dBm, -51dBm].
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getRSSI(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get extended RSRQ and RSRP signal quality.
   *
   * This function returns the RSRQ and RSRP signal quality indicators.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getSignalQuality(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                               void* args = NULL,
                               uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get information on the serving and neighbouring cells.
   *
   * This function returns information about the serving and neighbouring cells such as
   * operator, cell ID, RSSI, RSRP...
   *
   * @param type The type of cell information to retreive, defaults to the cell which is
   * currently serving the connection.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  getCellInformation(WalterModemSQNMONIReportsType type = WALTER_MODEM_SQNMONI_REPORTS_SERVING_CELL,
                     WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                     uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the identity of the modem (IMEI, IMEISV, SVN).
   *
   * This function retrieves the IMEI, IMEISV and SVN from the modem.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getIdentity(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Configure a TLS profile.
   *
   * This function should be called once in an initializer sketch that prepares the modem for
   * its intended use on this Walter. Configure a set of TLS profiles within the modem, with
   * optional client auth certificates, validation level (none/url/ca/url and ca) and TLS
   * version. Later HTTP/MQTT/CoAP/BlueCherry/Socket sessions can then use these preconfigured
   * profile ids.
   *
   * @note TLS 1.3 needs modem firmware LR8.2.2.1 or later. On older firmware a warning is logged.
   *
   * @param[in] profile_id Security profile id (1-6)
   * @param[in] tls_valid TLS validation level: nothing, URL, CA + period or all
   * @param[in] tls_version TLS version
   * @param[in] ca_cert_id CA certificate, 0-19 or 0xff to specify none
   * @param[in] client_ca_id Client TLS certificate index,0-19 or 0xff to specify
   * none
   * @param[in] client_priv_key_id Client TLS private key index, 0-19 or 0xff to specify
   * none
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool tlsConfigProfile(
      int profile_id, WalterModemTlsValidation tls_valid = WALTER_MODEM_TLS_VALIDATION_NONE,
      WalterModemTlsVersion tls_version = WALTER_MODEM_TLS_VERSION_12, uint8_t ca_cert_id = 0xff,
      uint8_t client_ca_id = 0xff, uint8_t client_priv_key_id = 0xff, WalterModemRsp* rsp = NULL,
      walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the current modem time and date.
   *
   * This function retrieves the current time and date from the modem.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getClock(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                       uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#pragma region CLASS PUBLIC METHODS PROTO

/**
 * =============================================================================================
 * MQTT FUNCTIONS
 * =============================================================================================
 */
#pragma region CLASS PUBLIC METHODS PROTO MQTT
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

  /**
   * @brief returns the last received mqttStatus.
   */
  [[deprecated("This method will be removed in a future release.")]]
  static WMMQTTConnRC getMqttStatus();

  /**
   * @brief Configure an MQTT client.
   *
   * This function configures an mqtt client, without connecting.
   *
   * @param[in] client_id MQTT client id to be used.
   * @param[in] username Username for auth.
   * @param[in] password Password for auth.
   * @param[in] tls_profile_id If not 0, TLS is used with the given profile (1-6).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttConfig(const char* client_id = "walter-mqtt-client", const char* username = NULL,
                         const char* password = NULL, uint8_t tls_profile_id = 0,
                         WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Disconnect an MQTT connection.
   *
   * This function disconnects the mqtt client connection to the broker.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttDisconnect(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Initialize MQTT and establish connection.
   *
   * This function initializes the mqtt client on the modem and establishes a connection.
   *
   * @param[in] hostname MQTT broker hostname.
   * @param[in] port Port to connect to.
   * @param[in] keep_alive Maximum time (in Seconds) allowed between communications with the broker.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttConnect(const char* hostname, uint16_t port, uint16_t keep_alive = 60,
                          WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Publish something through MQTT.
   *
   * This function publishes the passed data on the given MQTT topic using the connection
   * established earlier through mqttConnect.
   *
   * @param[in] topic The topic to publish on.
   * @param[in] buf Data to be published.
   * @param[in] buf_size Size of the data block.
   * @param[in] qos QOS 0=at most once 1=at least once 2=exactly once received.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttPublish(const char* topic, uint8_t* buf, uint16_t buf_size, uint8_t qos = 1,
                          WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Subscribe to a MQTT topic.
   *
   * This function subscribes to a given topic using the connection established earlier
   * through mqttConnect.
   *
   * @param[in] topic The topic to subscribe on.
   * @param[in] qos QOS 0=at most once 1=at least once 2=exactly once received.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttSubscribe(const char* topic, uint8_t qos = 1, WalterModemRsp* rsp = NULL,
                            walterModemCb cb = NULL, void* args = NULL,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Receive data from an incoming MQTT connection.
   *
   * @warning targetBufSize must be the message length reported by the ring event, see
   * mqttReceive.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use mqttReceive(topic, message_id, buf, buf_size, rsp, cb, "
               "args) instead")]]
  static bool mqttDidRing(const char* topic, uint8_t* targetBuf, uint16_t targetBufSize,
                          WalterModemRsp* rsp = NULL);

  /**
   * @brief Receives MQTT data from the modem buffer.
   *
   * This function will receive MQTT data from the modem buffer for a specific topic.
   *
   * The modem's response carries no length, so exactly buf_size bytes are read. Pass the message
   * length reported by the WALTER_MODEM_MQTT_EVENT_MESSAGE event (msg_length). A larger value makes
   * the command wait for bytes that never arrive until it times out.
   *
   * @param[in] topic The topic to receive data from.
   * @param[in] message_id The message ID to receive; if 0, receive the next message.
   * @param[out] buf User buffer to store the received data. No termination.
   * @param[in] buf_size The message length from the ring event, buf must hold at least this many
   * bytes. (1..4096)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool mqttReceive(const char* topic, int message_id, uint8_t* buf, size_t buf_size,
                          WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion

  /**
   * =============================================================================================
   * HTTP FUNCTIONS
   * =============================================================================================
   */

#pragma region CLASS PUBLIC METHODS PROTO HTTP
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

  /**
   * @brief Configure a HTTP profile.
   *
   * This function will configure a HTTP profile with parameters such as server name and auth
   * info. The profile info is stored persistently in the modem, so it is possible to store
   * connection info once, using an Arduino sketch to prepare all settings, and later rely on
   * this preconfigured profile in the modem without the need to set the parameters again in
   * the actual Arduino sketch used in production.
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[in] hostname The server name to connect to.
   * @param[in] port The port of the server to connect to.
   * @param[in] tls_profile_id If not 0, TLS is used with the given profile (1-6).
   * @param[in] use_basic_auth Set true to use basic auth and send username/pw.
   * @param[in] auth_user Username.
   * @param[in] auth_pass Password.
   * @param[in] max_timeout maximum data transfer time-out in seconds.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool httpConfigProfile(int profile_id, const char* hostname, uint16_t port = 80,
                                uint8_t tls_profile_id = 0, bool use_basic_auth = false,
                                const char* auth_user = "", const char* auth_pass = "",
                                uint16_t max_timeout = 120, uint16_t cnx_timeout = 60,
                                uint8_t inactivity_timeout = 15, WalterModemRsp* rsp = NULL,
                                walterModemCb cb = NULL, void* args = NULL,
                                uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Establish a HTTP connection.
   *
   * Make an HTTP connection using a predefined profile configured using httpConfigProfile.
   * Note that this modem command is buggy (see comment in httpGetContextStatus
   * implementation). It will also return OK while establishing the connection in the
   * background, so you need to poll with httpGetContextStatus to discover when the connection
   * is ready to be used.
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool httpConnect(int profile_id, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                          void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_HTTP_CONNECT_TIMEOUT_MS);

  /**
   * @brief Close a HTTP connection
   *
   * Close the HTTP connection for the given HTTP context. Avoid connect and disconnect if
   * possible (see comments in implementation).
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool httpClose(int profile_id, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                        void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the status of a HTTP context.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("This method will be removed in a future release.")]]
  static bool httpGetContextStatus(uint8_t profileId);

  /**
   * @brief Perform a HTTP GET, DELETE or HEAD request.
   *
   * No need to first open the connection with the buggy httpConnect command unless you need
   * TLS + a private key.
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[in] uri The URI.
   * @param[in] http_query_cmd GET, DELETE or HEAD.
   * @param[in] content_type_buf user buffer to store content type header in.
   * @param[in] content_type_buf_size Size of the user buffer, including terminating null
   * byte.
   * @param[in] extra_header_line Optional extra HTTP header line to send.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool httpQuery(int profile_id, const char* uri,
                        WalterModemHttpQueryCmd http_query_cmd = WALTER_MODEM_HTTP_QUERY_CMD_GET,
                        char* content_type_buf = NULL, uint16_t content_type_buf_size = 0,
                        const char* extra_header_line = NULL, WalterModemRsp* rsp = NULL,
                        walterModemCb cb = NULL, void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Perform a HTTP POST or PUT request.
   *
   * No need to first open the connection with the buggy httpConnect command unless you need
   * TLS + a private key.
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[in] uri The URI.
   * @param[in] buf Data to be sent to the server.
   * @param[in] buf_size Length of the data buffer to be sent to the server.
   * @param[in] http_send_cmd POST or PUT.
   * @param[in] http_post_param content type.
   * @param[in] content_type_buf user buffer to store content type header in.
   * @param[in] content_type_buf_size Size of the user buffer, including terminating null
   * byte.
   * @param[in] extra_header_line Optional extra HTTP header line to send.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  httpSend(int profile_id, const char* uri, uint8_t* buf, uint16_t buf_size,
           WalterModemHttpSendCmd http_send_cmd = WALTER_MODEM_HTTP_SEND_CMD_POST,
           WalterModemHttpPostParam http_post_param = WALTER_MODEM_HTTP_POST_PARAM_UNSPECIFIED,
           char* content_type_buf = NULL, uint16_t content_type_buf_size = 0,
           const char* extra_header_line = NULL, WalterModemRsp* rsp = NULL,
           walterModemCb cb = NULL, void* args = NULL,
           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Receive data from an incoming HTTP connection.
   *
   * @warning targetBufSize must be the data length reported by the ring event, see httpReceive.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use httpReceive(profileId, targetBuf, targetBufSize, rsp, "
               "cb, args) instead")]]
  static bool httpDidRing(uint8_t profileId, uint8_t* targetBuf, uint16_t targetBufSize,
                          WalterModemRsp* rsp = NULL);

  /**
   * @brief Receive HTTP data from the modem buffer.
   *
   * This function will receive HTTP data from the modem buffer for a specific profile.
   *
   * The modem's response carries no length, so exactly buf_size bytes are read. Pass the data
   * length reported by the WALTER_MODEM_HTTP_EVENT_RING event (data_len). A larger value makes the
   * command wait for bytes that never arrive until it times out, a smaller one fails the command
   * with WALTER_MODEM_STATE_NO_MEMORY.
   *
   * @param[in] profile_id The profile id of the HTTP context (0, 1 or 2).
   * @param[out] buf User buffer to store the received data. No termination.
   * @param[in] buf_size The data length from the ring event, buf must hold at least this many
   * bytes. (0..65535)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool httpReceive(int profile_id, uint8_t* buf, size_t buf_size, WalterModemRsp* rsp = NULL,
                          walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion

  /**
   * =============================================================================================
   * COAP FUNCTIONS
   * =============================================================================================
   */

#pragma region CLASS PUBLIC METHODS PROTO COAP
#if CONFIG_WALTER_MODEM_ENABLE_COAP

  /**
   * @brief Create a CoAP context.
   *
   * This function will create a CoAP context if it was not open yet. This needs to be done
   * before you can set headers or options or send or receive data.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[in] hostname The server name to connect to.
   * @param[in] port The port of the server to connect to.
   * @param[in] tls_profile_id If not 0, TLS is used with the given profile (1-6).
   * @param[in] local_port The local port to use (default 0=random).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapCreateContext(int profile_id, const char* hostname, int port,
                                int tls_profile_id = 0, int local_port = -1,
                                WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                                void* args = NULL,
                                uint32_t timeout_ms = WALTER_MODEM_CMD_COAP_CREATE_TIMEOUT_MS);

  /**
   * @brief Close a CoAP context.
   *
   * This function will close a CoAP context previously opened with coapCreateContext. To
   * change parameters such as the server name, you must first close the context using this
   * call. Eventually the context will be automatically closed after the timeout.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapClose(int profile_id, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                        void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the connection status of a CoAP context.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   *
   * @return True if context with the profile id is connected, false if not.
   */
  [[deprecated("This method will be removed in a future release.")]]
  static bool coapGetContextStatus(int profileId);

  /**
   * @brief Set a CoAP header.
   *
   * This function will set the header of the next message to send. This is not necessary,
   * if you do not set the header the message id and the token will be set to random values.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[in] message_id The message id of the next message to send.
   * @param[in] token The token of the next message to send as a string of 16 hex digits
   * for a max token length of 8 bytes, with default value "NO_TOKEN" which is the magic value to
   * send a datagram without token.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapSetHeader(int profile_id, int message_id = 1, const char* token = "NO_TOKEN",
                            WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Set the options for the next CoAP message.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[in] action The action code of the option.
   * @param[in] code The code of the options.
   * @param[in] values The values array, expected as a comma delimited string of up to 6
   * strings or recognized option values (see WalterModemCoapOptValue)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapSetOptions(int profile_id, WalterModemCoapOptAction action,
                             WalterModemCoapOptCode code, const char* const values = NULL,
                             WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Send a datagram (with header set and options set before)
   *
   * This function will send a CoAP message.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[in] type The type of message (NON, CON, ACK, RST).
   * @param[in] methodRsp The method or response code.
   * @param[in] buf_size The length of the transmit buffer. (1-1024)
   * @param[in] buf User buffer to transmit.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapSendData(int profile_id, WalterModemCoapSendType type,
                           WalterModemCoapSendMethodRsp method_rsp, int buf_size, uint8_t* buf,
                           WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Receive data from an incoming CoAP connection.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use coapReceive(profile_id, message_id, buf, buf_size, rsp, cb, args) "
               "instead")]]
  static bool coapDidRing(uint8_t profileId, uint8_t* targetBuf, uint16_t targetBufSize,
                          WalterModemRsp* rsp = NULL);

  /**
   * @brief Receives CoAP data from the modem buffer.
   *
   * @param[in] profile_id CoAP profile id. (0, 1 or 2)
   * @param[in] message_id CoAP message identifier to receive.
   * @param[out] buf User buffer to store the received data. No termination.
   * @param[in] buf_size Size of the buffer (maximum bytes to receive). (1-1024)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool coapReceive(int profile_id, int message_id, uint8_t* buf, size_t buf_size,
                          WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion

  /**
   * =============================================================================================
   * SOCKET FUNCTIONS
   * =============================================================================================
   */

#pragma region CLASS PUBLIC METHODS PROTO SOCKETS
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

  /**
   * @brief Configure a new socket in a certain PDP context.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketConfig(socket_id, pdp_ctx_id, mtu, exchange_timeout, conn_timeout, "
               "send_delay_ms, rsp, cb, args) instead")]]
  static bool socketConfig(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                           int pdp_ctx_id = 1, uint16_t mtu = 300, uint16_t exchangeTimeout = 90,
                           uint16_t connTimeout = 60, uint16_t sendDelayMs = 5000,
                           int socket_id = -1);

  /**
   * @brief Configure a new socket in a certain PDP context.
   *
   * This function will configure a new socket. After socket configuration one can set additional
   * socket settings and use the socket for communication.
   *
   * @param[in] socket_id The id of the socket. (1-6)
   * @param[in] pdp_ctx_id The PDP context id.
   * @param[in] mtu The maximum transmission unit used by the socket.
   * @param[in] exchange_timeout The maximum number of seconds this socket can be
   * inactive.
   * @param[in] conn_timeout The maximum number of seconds this socket can try to
   * connect.
   * @param[in] send_delay_ms The number of milliseconds send delay.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketConfig(int socket_id, int pdp_ctx_id = 1, uint16_t mtu = 300,
                           uint16_t exchange_timeout = 0, uint16_t conn_timeout = 20,
                           uint16_t send_delay_ms = 5000, WalterModemRsp* rsp = NULL,
                           walterModemCb cb = NULL, void* args = NULL,
                           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Configure the socket extended parameters.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketConfigExtended(socket_id, ring_mode, recv_mode, keep_alive, "
               "listen_mode, send_mode, rsp, cb, args) instead")]]
  static bool socketConfigExtended(
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL, int socket_id = -1,
      WalterModemSocketRingMode ringMode = WALTER_MODEM_SOCKET_RING_MODE_DATA_AMOUNT,
      WalterModemSocketRecvMode recvMode = WALTER_MODEM_SOCKET_RECV_MODE_TEXT, int keepAlive = 0,
      WalterModemSocketListenMode listenMode = WALTER_MODEM_SOCKET_LISTEN_MODE_DISABLED,
      WalterModemsocketSendMode sendMode = WALTER_MODEM_SOCKET_SEND_MODE_TEXT);

  /**
   * @brief Configure the socket extended parameters.
   *
   * This function configures the socket extended parameters.
   *
   * @param[in] socket_id The id of the socket. (1-6)
   * @param[in] ring_mode The format of the ring notification. The data view mode delivers the
   * received bytes in the ring event and only works with WALTER_MODEM_SOCKET_RECV_MODE_TEXT.
   * @param[in] recv_mode The data recv mode of the socket
   * @param[in] keep_alive The keepAlive time (currently unused)
   * @param[in] listen_mode Should the socket auto accept incoming connections.
   * @param[in] send_mode The format of the send data.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketConfigExtended(
      int socket_id,
      WalterModemSocketRingMode ring_mode = WALTER_MODEM_SOCKET_RING_MODE_DATA_AMOUNT,
      WalterModemSocketRecvMode recv_mode = WALTER_MODEM_SOCKET_RECV_MODE_TEXT, int keep_alive = 0,
      WalterModemSocketListenMode listen_mode = WALTER_MODEM_SOCKET_LISTEN_MODE_DISABLED,
      WalterModemsocketSendMode send_mode = WALTER_MODEM_SOCKET_SEND_MODE_TEXT,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Enable or disable (D)TLS on a socket.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated(
      "Use socketConfigSecure(socket_id, enable_tls, tls_profile_id, rsp, cb, args) instead")]]
  static bool socketConfigSecure(bool enableTLS, int tls_profile_id = 1, int profileId = -1,
                                 WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                                 void* args = NULL);

  /**
   * @brief Enable or disable (D)TLS on a socket.
   *
   * This function will enable or disable (D)TLS on a socket. This can only be done when
   * the socket is not connected.
   *
   * @param[in] socket_id The id of the socket profile. (1-6)
   * @param[in] enable_tls True to enable TLS, false to disable it.
   * @param[in] tls_profile_id If not 0, TLS is used with the given profile (1-6).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketConfigSecure(int socket_id, bool enable_tls, int tls_profile_id = 1,
                                 WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                                 void* args = NULL,
                                 uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Dial a socket after which data can be exchanged.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketDial(socket_id, protocol, remote_port, remote_host, local_port, "
               "accept_any_remote, rsp, cb, args) instead")]]
  static bool socketDial(
      const char* remoteHost, uint16_t remotePort, uint16_t localPort = 0,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      WalterModemSocketProto protocol = WALTER_MODEM_SOCKET_PROTO_UDP,
      WalterModemSocketAcceptAnyRemote acceptAnyRemote = WALTER_MODEM_ACCEPT_ANY_REMOTE_DISABLED,
      int profileId = -1);

  /**
   * @brief Dial a socket after which data can be exchanged.
   *
   * This function will dial a socket to a remote host. When the dial is successful data can
   * be exchanged.
   *
   * @param[in] socket_id The id of the socket. (1-6)
   * @param[in] protocol The protocol to use.
   * @param[in] remote_port The remote port to dial on.
   * @param[in] remote_host The remote IPv4/IPv6 or hostname to dial to.
   * @param[in] local_port The local port in case of an UDP socket.
   * @param[in] accept_any_remote Determines whether receive/send UDP datagrams from/to
   * another address than remoteHost:remotePort are allowed.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketDial(
      int socket_id, WalterModemSocketProto protocol, uint16_t remote_port, const char* remote_host,
      uint16_t local_port = 0,
      WalterModemSocketAcceptAnyRemote accept_any_remote = WALTER_MODEM_ACCEPT_ANY_REMOTE_DISABLED,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_SOCKET_DIAL_TIMEOUT_MS);

  /**
   * @brief Close a socket.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketClose(socket_id, rsp, cb, args) instead")]]
  static bool socketClose(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          int socket_id = -1);

  /**
   * @brief Close a socket.
   *
   * This function closes a socket. Sockets can only be closed when they are suspended, active
   * socket connections cannot be closed.
   *
   * @param[in] socket_id The id of the socket to close. (1-6)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketClose(int socket_id, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                          void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_SOCKET_CLOSE_TIMEOUT_MS);

  /**
   * @brief Send data over a socket.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketSend(socket_id, buf, buf_size, rai, rsp, cb, args) instead")]]
  static bool socketSend(uint8_t* data, uint32_t dataSize, WalterModemRsp* rsp = NULL,
                         walterModemCb cb = NULL, void* args = NULL,
                         WalterModemRAI rai = WALTER_MODEM_RAI_NO_INFO, int socket_id = -1);

  /**
   * @brief Send a string over a socket.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketSend(socket_id, buf, buf_size, rai, rsp, cb, args) instead")]]
  static bool socketSend(char* str, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                         void* args = NULL, WalterModemRAI rai = WALTER_MODEM_RAI_NO_INFO,
                         int socket_id = -1);

  /**
   * @brief Send data over a socket.
   *
   * This function will send data over a socket.
   *
   * @param[in] socket_id The id of the socket. (1-6)
   * @param[in] buf The data to send.
   * @param[in] buf_size The number of bytes to transmit. (1-1500)
   * @param[in] rai The release assistance information.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketSend(int socket_id, uint8_t* buf, uint16_t buf_size,
                         WalterModemRAI rai = WALTER_MODEM_RAI_NO_INFO, WalterModemRsp* rsp = NULL,
                         walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief This function listens for incoming socket connections.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketListen(socket_id, protocol, listen_state, listen_port, "
               "rsp, cb, args) instead")]]
  static bool
  socketListen(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
               int profileId = -1, WalterModemSocketProto protocol = WALTER_MODEM_SOCKET_PROTO_TCP,
               WalterModemSocketListenState listenState = WALTER_MODEM_SOCKET_LISTEN_STATE_IPV4,
               int socketListenPort = 0);

  /**
   * @brief This function listens for incoming socket connections.
   *
   * @param[in] socket_id The id of the socket to listen to. (1-6)
   * @param[in] protocol The protocol of the listening socket.
   * @param[in] listen_state The state to listen on.
   * @param[in] listen_port The port to listen on.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  socketListen(int socket_id, WalterModemSocketProto protocol,
               WalterModemSocketListenState listen_state = WALTER_MODEM_SOCKET_LISTEN_STATE_IPV4,
               int listen_port = 0, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
               void* args = NULL, uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Accepts an incoming socket connetion.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketAccept(socket_id, connection_mode, rsp, cb, args) instead")]]
  static bool socketAccept(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                           int profileId = -1, bool commandMode = false);

  /**
   * @brief Accepts an incoming socket connetion.
   *
   * This function will accept an incoming connection after a connection event has been received.
   *
   * @param[in] socket_id The id of the socket to accept. (1-6)
   * @param[in] connection_mode The connection mode.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @warning This function must be preceded by a call to socketListen.
   * @warning An incoming socket connection URC must have been received prior.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketAccept(int socket_id, bool connection_mode = false, WalterModemRsp* rsp = NULL,
                           walterModemCb cb = NULL, void* args = NULL,
                           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Do not use anymore")]]
  static uint16_t socketAvailable(int profileId = -1);

  /**
   * @brief Receives socket data from the modem buffer.
   *
   * @deprecated This method is deprecated and will be removed in a future release.
   */
  [[deprecated("Use socketReceive(socket_id, buf, buf_size, rsp, cb, args) instead")]]
  static bool socketReceive(uint16_t receiveCount, size_t targetBufSize, uint8_t* targetBuf,
                            int profileId = -1, WalterModemRsp* rsp = NULL);

  /**
   * @brief Receives socket data from the modem buffer.
   *
   * @param[in] socket_id The id of the socket to receive from. (1-6)
   * @param[out] buf User buffer to store the received data. No termination.
   * @param[in] buf_size Size of the buffer (maximum bytes to receive). (1-1500)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketReceive(int socket_id, uint8_t* buf, size_t buf_size,
                            WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief This function updates all the socket states and returns the current state for the
   * requested socket.
   *
   * @param[in] socket_id The socket id to retrieve the current state. (1-6)
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static WalterModemSocketState
  socketGetState(int socket_id = 0, uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Resumes a suspended socket connection.
   *
   * @param[in] socket_id The id of the socket to resume. (1-6)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool socketResume(int socket_id, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                           void* args = NULL,
                           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion

  /**
   * =============================================================================================
   * GNSS FUNCTIONS
   * ============================================================================================
   */

#pragma region CLASS PUBLIC METHODS PROTO GNSS
#if CONFIG_WALTER_MODEM_ENABLE_GNSS

  /**
   * @brief Configure Walter's GNSS receiver.
   *
   * This function will configure the GNSS receiver. The settings are persistent over reboots
   * but it could be that they need to be set again after a modem firmware upgrade. Inbetween
   * fixes this function could be used to change the sensitivity mode. It is recommended to
   * run this function at least once before GNSS is used.
   *
   * @param[in] sens_mode The sensitivity mode.
   * @param[in] acq_mode The acquisition mode.
   * @param[in] loc_mode The GNSS location mode.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  gnssConfig(WalterModemGNSSSensMode sens_mode = WALTER_MODEM_GNSS_SENS_MODE_HIGH,
             WalterModemGNSSAcqMode acq_mode = WALTER_MODEM_GNSS_ACQ_MODE_COLD_WARM_START,
             WalterModemGNSSLocMode loc_mode = WALTER_MODEM_GNSS_LOC_MODE_ON_DEVICE_LOCATION,
             WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the current GNSS assistance data status.
   *
   * This function retrieves the status of the assistance data currently loaded in the GNSS
   * subsystem.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool gnssGetAssistanceStatus(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                                      void* args = NULL,
                                      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Update the GNSS assistance data.
   *
   * This function will connect to the cloud to download the requested type of assistance data
   * and update the GNSS subsystem with this date. The most efficient type of assistance data
   * is real-time ephemeris.
   *
   * @param[in] type The type of GNSS assistance data to update.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "+LPGNSSASSISTANCE:" response, false otherwise.
   */
  static bool gnssUpdateAssistance(
      WMGNSSAssistanceType type = WALTER_MODEM_GNSS_ASSISTANCE_TYPE_REALTIME_EPHEMERIS,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Perform a GNSS action.
   *
   * This function programs the GNSS subsystem to perform a certain action.
   *
   * @param[in] action The action for the GNSS subsystem to perform.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  gnssPerformAction(WalterModemGNSSAction action = WALTER_MODEM_GNSS_ACTION_GET_SINGLE_FIX,
                    WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                    uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);
  /**
   * @brief sets the UTC time for gnss usage
   *
   * @param[in] epoch_time (unix timestamp, see getClock)
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool gnssSetUTCTime(uint64_t epoch_time, WalterModemRsp* rsp = NULL,
                             walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief gets the UTC time for gnss usage
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   *
   * @note
   * the utc time can be found in the clock portion of the rspData.
   */
  static bool gnssGetUTCTime(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#endif
#pragma endregion
#pragma endregion // CLASS PUBLIC METHODS PROTO
#pragma region CLASS PUBLIC METHODS MODEM_STATE

  /**
   * @brief Get the network registration state.
   *
   * Queries the modem with AT+CEREG? even when unsolicited reports are disabled. If the
   * query receives no registration state, the last known state is returned.
   *
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return The last known registration state, or WALTER_MODEM_NETWORK_REG_NOT_SEARCHING if
   * the query could not be queued.
   */
  static WalterModemNetworkRegState
  getNetworkRegState(uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the operational state of the modem.
   *
   * This function will request the operational state the modem is currently in.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getOpState(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Set the operational state of the modem.
   *
   * This function will set the operational state of the modem.
   *
   * @param[in] op_state The new operational state of the modem.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setOpState(WalterModemOpState op_state, WalterModemRsp* rsp = NULL,
                         walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_CFUN_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS MODEM_STATE
#pragma region CLASS PUBLIC METHODS RADIO

  /**
   * @brief Get the selected RAT (Radio Access Technology).
   *
   * This function will request the Radio Access Technology which the modem should apply.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getRAT(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                     uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Set the RAT (Radio Access Technology).
   *
   * This function will set the Radio Access Technology which the modem should apply.
   *
   * @param[in] rat The new RAT.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setRAT(WalterModemRAT rat, WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                     void* args = NULL, uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the radio bands that the modem is configured to use.
   *
   * This function will retrieve the bands which are used to connect to the mobile network.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getRadioBands(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Set the radio bands the modem will use.
   *
   * This function configures the radio bands the modem will use.
   *
   * @param[in] rat Radio access technology
   * @param[in] bands Bitset of WalterModemBand bits to specify the bands
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setRadioBands(WalterModemRAT rat, uint32_t bands, WalterModemRsp* rsp = NULL,
                            walterModemCb cb = NULL, void* args = NULL,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS RADIO
#pragma region CLASS PUBLIC METHODS SIM_MANAGEMENT

  /**
   * @brief Get the SIM state.
   *
   * This function will get the state of the SIM card.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getSIMState(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                          uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the SIM ICCID and/or eUICCID.
   *
   * The function will receive the ICCID (Integrated Circuit Card ID) and eUICCID (embedded
   * Universal Integrated Circuit Card ID) of the installed SIM card. For this function to be
   * able to actually read these numbers from the SIM, the modem must be in the
   * WALTER_MODEM_OPSTATE_FULL or WALTER_MODEM_OPSTATE_NO_RF operational state.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getSIMCardID(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                           uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the IMSI on the SIM card.
   *
   * This function will receive the IMSI (International Mobile Subscriber Identity) number
   * which is currently active on the SIM card. For this function to be able to actually read
   * the IMSI from the SIM, the modem must be in the WALTER_MODEM_OPSTATE_FULL or
   * WALTER_MODEM_OPSTATE_NO_RF operational state.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getSIMCardIMSI(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Set the SIM card's PIN code.
   *
   * This function will set the PIN code of the SIM card. It is required that the modem is in
   * the FULL or NO_RF operational state.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param[in] pin The PIN code of the SIM card or NULL for no pin.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool unlockSIM(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                        const char* pin = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_SIM_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS SIM_MANAGEMENT
#pragma region CLASS PUBLIC METHODS NETWORK
  /**
   * @brief Set the network selection mode.
   *
   * This function will set-up the network selection mode that Walter should use. This command
   * is only available when the the modem is in the fully operational state.
   *
   * @param[in] mode The network selection mode.
   * @param[in] operator_name The network operator name in case manual selection has been chosen.
   * @param[in] format The format in which the network operator name is passed.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setNetworkSelectionMode(
      WalterModemNetworkSelMode mode = WALTER_MODEM_NETWORK_SEL_MODE_AUTOMATIC,
      const char* operator_name = NULL,
      WalterModemOperatorFormat format = WALTER_MODEM_OPERATOR_FORMAT_LONG_ALPHANUMERIC,
      WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
      uint32_t timeout_ms = WALTER_MODEM_CMD_COPS_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS NETWORK
#pragma region CLASS PUBLIC METHODS POWER_SAVING

  /**
   * @brief Configure Power Saving Mode Setting.
   *
   * This function will control whether PSM should be applied, and request the Power Saving
   * Mode setting that Walter should use. This is only a request, see the unsolicited result
   * codes provided by +CEREG for the Active Time value and the extended periodic TAU value
   * that are allocated to Walter by the network.
   *
   * @param[in] mode Enable or disable the use of PSM.
   * @param[in] reqTau The requested extended periodic TAU value (T3412).
   * @param[in] req_active The requested Active Time value (T3324).
   * @param[out] rsp Modem response structure to save the result in.
   * @param[in] cb Callback function, if set this function will not block.
   * @param[in] args Argument to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool configPSM(WalterModemPSMMode mode = WALTER_MODEM_PSM_DISABLE,
                        const char* req_tau = NULL, const char* req_active = NULL,
                        WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                        uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Configure extended DRX Setting.
   *
   * This function will control whether extended DRX should be applied, and configure the
   * requested eDRX value and Paging Time Window.
   *
   * @param[in] mode Enable or disable the use of eDRX.
   * @param[in] req_edrx_val The requested eDRX value.
   * @param[in] req_ptw The requested Paging Time Window.
   * @param[out] rsp Modem response structure to save the result in.
   * @param[in] cb Callback function, if set this function will not block.
   * @param[in] args Argument to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool configEDRX(WalterModemEDRXMode mode = WALTER_MODEM_EDRX_DISABLE,
                         const char* req_edrx_val = NULL, const char* req_ptw = NULL,
                         WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Encode a TAU duration for use in PSM configuration.
   *
   * This function will encode a given duration into the nearest duration that can be encoded
   * according to  the 3GPP specification for use in timer T3412 (TAU)
   *
   * @warning This function is an approximation because of the encoding used over the wire.
   *
   * @param[in] seconds Duration in seconds
   * @param[in] minutes Duration in minutes
   * @param[in] hours  Duration in hours
   * @param[out] actual_duration_seconds Pointer in which the actual requested duration
   * can be saved.
   *
   * @return The interval encoded into the 3GPP standard format.
   */
  static uint8_t durationToTAU(uint32_t seconds = 0, uint32_t minutes = 0, uint32_t hours = 0,
                               uint32_t* actual_duration_seconds = nullptr);

  /**
   * @brief Converts a given duration of seconds, minutes to a req_active approximation
   *
   * This function will encode a given duration into the nearest duration that can be encoded
   * according to  the 3GPP specification for use in timer T3324 (active time).
   *
   * @warning This function is an approximation because it uses a multiplier internally.
   *
   * @param[in] seconds Duration in seconds
   * @param[in] minutes Duration in minutes
   * @param[out] actual_duration_seconds Pointer in which the actual requested duration
   * can be saved.
   *
   * @return The duration encoded into the 3GPP standard format.
   */
  static uint8_t durationToActiveTime(uint32_t seconds = 0, uint32_t minutes = 0,
                                      uint32_t* actual_duration_seconds = nullptr);

#pragma endregion // CLASS PUBLIC METHODS POWER_SAVING
#pragma region CLASS PUBLIC METHODS PDP_CONTEXT

  /**
   * @brief define a new packet data protocol (PDP) context.
   *
   * This function will define a new packet data protocol with the the primary contextID(1).
   *
   * @param[in] pdp_ctx_id The PDP context id.
   * @param[in] apn The access point name.
   * @param[out] rsp Modem response structure to save the result in.
   * @param[in] cb Callback function, if set this function will not block.
   * @param[in] args Argument to pass to the callback.
   * @param[in] type The type of PDP context to create.
   * @param[in] pdpAddress PDP address.
   * @param[in] headerComp The type of header compression to use.
   * @param[in] dataComp The type of data compression to use.
   * @param[in] ipv4AllocMethod The IPv4 alloction method.
   * @param[in] requestType The type of PDP requests.
   * @param[in] pcscfMethod The method to use for P-CSCF discovery.
   * @param[in] forIMCN Set when this PDP ctx is used for IM CN signalling.
   * @param[in] useNSLPI Set when NSLPI is used.
   * @param[in] useSecurePCO Set to use secure protocol config options.
   * @param[in] useNASIPv4MTUDiscovery Set to use NAS for IPv4 MTU discovery.
   * @param[in] useLocalAddrInd Set when local IPs are supported in the TFT.
   * @param[in] useNASNonIPMTUDiscovery Set for NAS based no-IP MTU discovery.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool definePDPContext(
      int pdp_ctx_id = 1, const char* apn = NULL, WalterModemRsp* rsp = NULL,
      walterModemCb cb = NULL, void* args = NULL,
      WalterModemPDPType type = WALTER_MODEM_PDP_TYPE_IP, const char* pdpAddress = NULL,
      WalterModemPDPHeaderCompression headerComp = WALTER_MODEM_PDP_HCOMP_OFF,
      WalterModemPDPDataCompression dataComp = WALTER_MODEM_PDP_DCOMP_OFF,
      WalterModemPDPIPv4AddrAllocMethod ipv4AllocMethod = WALTER_MODEM_PDP_IPV4_ALLOC_NAS,
      WalterModemPDPRequestType requestType = WALTER_MODEM_PDP_REQUEST_NEW_OR_HANDOVER,
      WalterModemPDPPCSCFDiscoveryMethod pcscfMethod = WALTER_MODEM_PDP_PCSCF_AUTO,
      bool forIMCN = false, bool useNSLPI = false, bool useSecurePCO = false,
      bool useNASIPv4MTUDiscovery = false, bool useLocalAddrInd = false,
      bool useNASNonIPMTUDiscovery = false,
      uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Authenticate a PDP context.
   *
   * When a PDP context's APN requires authentication this function will prepare the PDP
   * context for this authentication. When this function is executed for a PDP context with
   * 'NONE' as the selected authentication method this is a no-op.
   *
   * @param[in] auth_proto The authentication protocol to use.
   * @param[in] auth_user The authentication username or NULL.
   * @param[in] auth_pass The authentication password or NULL.
   * @param[in] pdp_ctx_id The PDP context id or -1 to re-use the last one.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool
  setPDPAuthParams(WalterModemPDPAuthProtocol auth_proto = WALTER_MODEM_PDP_AUTH_PROTO_NONE,
                   const char* auth_user = NULL, const char* auth_pass = NULL, int pdp_ctx_id = -1,
                   WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                   uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Activate or deactivate a PDP context.
   *
   * This function activates or deactivates a given PDP context. A PDP context must be
   * activated before it can be attached to.
   *
   * @param[in] active True to activate the PDP context, false to deactivate.
   * @param[in] pdp_ctx_id The PDP context id or -1 to re-use the last one.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setPDPContextActive(bool active = true, int pdp_ctx_id = -1,
                                  WalterModemRsp* rsp = NULL, walterModemCb cb = NULL,
                                  void* args = NULL,
                                  uint32_t timeout_ms = WALTER_MODEM_CMD_CGACT_TIMEOUT_MS);

  /**
   * @brief Attach the defined PDP contexts.
   *
   * This function will attach to or detach from a packet domain service.
   *
   * @param[in] attach True to attach, false to detach.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool setNetworkAttachmentState(bool attach = true, WalterModemRsp* rsp = NULL,
                                        walterModemCb cb = NULL, void* args = NULL,
                                        uint32_t timeout_ms = WALTER_MODEM_CMD_CGATT_TIMEOUT_MS);

  /**
   * @brief Get a list of PDP addresses of a PDP context.
   *
   * This function will retrieve the list of PDP addresses of the requested PDP context id.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param[in] pdp_ctx_id The PDP context id or -1 to re-use the last one.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getPDPAddress(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                            int pdp_ctx_id = -1,
                            uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS PDP_CONTEXT
#pragma region CLASS PUBLIC METHODS MOTA
#if CONFIG_WALTER_MODEM_ENABLE_MOTA

  /**
   * @brief Offline update modem firmware from a file on flash.
   *
   * Upgrades the modem from a file called mota.dup on the FAT partition, which has to be put
   * there with esptool beforehand. The transfer buffer is the library's own, so nothing has to be
   * supplied.
   *
   * Do not combine with a running BlueCherry session: both drive the same STP transfer state.
   */
  static void offlineMotaUpgrade();

#endif
#pragma endregion
#pragma region CLASS PUBLIC METHODS TEMPERATURE_MONITOR

  /**
   * @brief Configure the temperature monitor.
   *
   * This function configures the temperature monitor of the modem. It allows setting
   * thresholds for extreme low, warning low, warning high, and extreme high temperatures.
   * The mode parameter determines how the temperature monitor operates.
   *
   * @param[in] mode The temperature monitor mode.
   * @param[in] extreme_low The extreme low temperature threshold.
   * @param[in] warning_low The warning low temperature threshold.
   * @param[in] warning_high The warning high temperature threshold.
   * @param[in] extreme_high The extreme high temperature threshold.
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool configTemperatureMonitor(WalterModemTempMonitorMode mode, int8_t extreme_low = -40,
                                       int8_t warning_low = -30, int8_t warning_high = 80,
                                       int8_t extreme_high = 90, WalterModemRsp* rsp = NULL,
                                       walterModemCb cb = NULL, void* args = NULL,
                                       uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the current temperature from the modem.
   *
   * This function retrieves the current temperature from the modem.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getTemperature(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                             uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS TEMPERATURE_MONITOR
#pragma region CLASS PUBLIC METHODS VOLTAGE_MONITOR

  /**
   * @brief Configure the voltage monitor.
   *
   * This function configures the voltage monitor of the modem. It allows setting
   * a threshold for low voltage detection and a period for measurements.
   *
   * @param[in] mode The voltage monitor mode.
   * @param[in] threshold The voltage threshold (in tenths of a volt).
   * @param[in] period Time between measurements in seconds (default 30).
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool configVoltageMonitor(WalterModemVoltageMonitorMode mode, uint16_t threshold = 25,
                                   uint16_t period = 30, WalterModemRsp* rsp = NULL,
                                   walterModemCb cb = NULL, void* args = NULL,
                                   uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

  /**
   * @brief Get the current voltage configuration and reading from the modem.
   *
   * This function retrieves the current voltage monitor configuration and voltage reading.
   *
   * @param[out] rsp Pointer to the response structure to save the result in.
   * @param[in] cb Callback function, if not NULL this function will not block.
   * @param[in] args Arguments to pass to the callback.
   * @param timeout_ms Milliseconds to wait for the modem's reply, per attempt.
   *
   * @return True on "OK" response, false otherwise.
   */
  static bool getVoltage(WalterModemRsp* rsp = NULL, walterModemCb cb = NULL, void* args = NULL,
                         uint32_t timeout_ms = WALTER_MODEM_CMD_DEFAULT_TIMEOUT_MS);

#pragma endregion // CLASS PUBLIC METHODS VOLTAGE_MONITOR
#pragma region CLASS PUBLIC METHODS EVENT_HANDLERS

  /**
   * @brief Set the network event handler.
   *
   * This function sets the handler that is called when a network event occurs.
   * When this function is called multiple times, only the last handler will be set. To remove
   * the network event handler, this function must be called with a nullptr as the
   * handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setNetworkEventHandler(walterModemNetworkEventHandler handler = nullptr,
                                     void* args = nullptr);

  /**
   * @brief Set the system event handler.
   *
   * This function sets the handler that is called when a system event occurs. When this
   * function is called multiple times, only the last handler will be set. To remove
   * the system event handler, this function must be called with a nullptr as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setSystemEventHandler(walterModemSystemEventHandler handler = nullptr,
                                    void* args = nullptr);

  /**
   * @brief Set the temperature event handler.
   *
   * This function sets the handler that is called when a temperature event occurs (URC).
   * When this function is called multiple times, only the last handler will be set.
   * To remove the temperature event handler, this function must be called with a nullptr.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setTemperatureEventHandler(walterModemTemperatureEventHandler handler = nullptr,
                                         void* args = nullptr);

  /**
   * @brief Set the voltage event handler.
   *
   * This function sets the handler that is called when a voltage event occurs (URC).
   * When this function is called multiple times, only the last handler will be set.
   * To remove the voltage event handler, this function must be called with a nullptr.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setVoltageEventHandler(walterModemVoltageEventHandler handler = nullptr,
                                     void* args = nullptr);

#if CONFIG_WALTER_MODEM_ENABLE_GNSS

  /**
   * @brief Set the GNSS event handler.
   *
   * This function sets the handler that is called when a GNSS fix was obtained or when the
   * receiver has given up. When this function is called multiple times only the last handler
   * will be set. To remove the GNSS fix handler this function must be called with a nullptr
   * as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setGNSSEventHandler(walterModemGNSSEventHandler handler = nullptr, void* args = NULL);

  /**
   * @deprecated Use setGNSSEventHandler instead.
   */
  [[deprecated("Use setGNSSEventHandler instead")]]
  static void gnssSetEventHandler(walterModemGNSSEventHandler handler = nullptr, void* args = NULL);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_MQTT

  /**
   * @brief Set the MQTT event handler.
   *
   * This function sets the callback handler that is called when the modem reports a MQTT-related
   * unsolicited result code (URC). When this function is called multiple times, only the last
   * handler will be set. To remove the MQTT event handler, this function must be called with a
   * nullptr as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setMQTTEventHandler(walterModemMQTTEventHandler handler = nullptr, void* args = NULL);

  /**
   * @deprecated Use setMQTTEventHandler instead.
   */
  [[deprecated("Use setMQTTEventHandler instead")]]
  static void mqttSetEventHandler(walterModemMQTTEventHandler handler = nullptr, void* args = NULL);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_HTTP

  /**
   * @brief Set the HTTP event handler.
   *
   * This function sets the callback handler that is called when the modem reports a HTTP-related
   * unsolicited result code (URC). When this function is called multiple times, only the last
   * handler will be set. To remove the HTTP event handler, this function must be called with a
   * nullptr as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setHTTPEventHandler(walterModemHttpEventHandler handler = nullptr, void* args = NULL);

  /**
   * @deprecated Use setHTTPEventHandler instead.
   */
  [[deprecated("Use setHTTPEventHandler instead")]]
  static void httpSetEventHandler(walterModemHttpEventHandler handler = nullptr, void* args = NULL);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_COAP

  /**
   * @brief Set the CoAP event handler.
   *
   * This function sets the callback handler that is called when the modem reports a CoAP-related
   * unsolicited result code (URC). When this function is called multiple times, only the last
   * handler will be set. To remove the CoAP event handler, this function must be called with a
   * nullptr as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setCoAPEventHandler(walterModemCoAPEventHandler handler = nullptr, void* args = NULL);

  /**
   * @deprecated Use setCoAPEventHandler instead.
   */
  [[deprecated("Use setCoAPEventHandler instead")]]
  static void coapSetEventHandler(walterModemCoAPEventHandler handler = nullptr, void* args = NULL);

#endif
#if CONFIG_WALTER_MODEM_ENABLE_SOCKETS

  /**
   * @brief Set the Socket event handler.
   *
   * This function sets the callback handler that is called when the modem reports a Socket-related
   * unsolicited result code (URC). When this function is called multiple times, only the last
   * handler will be set. To remove the Socket event handler, this function must be called with a
   * nullptr as the handler.
   *
   * @param[in] handler The handler function.
   * @param[in] args handler arguments.
   *
   * @return None.
   */
  static void setSocketEventHandler(walterModemSocketEventHandler handler = nullptr,
                                    void* args = NULL);

  /**
   * @deprecated Use setSocketEventHandler instead.
   */
  [[deprecated("Use setSocketEventHandler instead")]]
  static void socketSetEventHandler(walterModemSocketEventHandler handler = nullptr,
                                    void* args = NULL);

#endif
#pragma endregion
#pragma endregion // CLASS PUBLIC METHODS

  /**
   * =============================================================================================
   * DEPRECATION TYPES AND DEFINITIONS
   * USED FOR BACKWARDS COMPATIBILITY
   * =============================================================================================
   */

#pragma region CLASS PUBLIC DEPRECATION
#pragma endregion // CLASS PUBLIC DEPRECATION
#pragma endregion // CLASS PUBLIC
};

#pragma endregion // CLASS
#endif