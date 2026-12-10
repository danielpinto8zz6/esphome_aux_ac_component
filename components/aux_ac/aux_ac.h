// Custom ESPHome component for AUX-based air conditioners
// Need some soldering skills
// Source code and detailed instructions are available on github: https://github.com/GrKoR/esphome_aux_ac_component
/// немного переработанная версия старого компонента
#pragma once

#include <cinttypes>
#include <cmath>
#include <cstdio>

#include <cstring>
#include <string>
#include <vector>
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_SELECT
#include "esphome/components/select/select.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"


namespace esphome
{
    namespace aux_ac
    {


        using climate::ClimateFanMode;
        using climate::ClimateMode;
        using climate::ClimatePreset;
        using climate::ClimateSwingMode;
        using climate::ClimateTraits;
        using climate::ClimateModeMask;
        using climate::ClimateSwingModeMask;
        using climate::ClimatePresetMask;

//****************************************************************************************************************************************************
//**************************************************** Packet logger configuration *******************************************************************
//****************************************************************************************************************************************************
// v.0.2.9: замена директиве HOLMS
#ifdef HOLMS
#undef HOLMS
#warning "HOLMS was deprecated in v.0.2.9. Use HOLMES_x instead (see below)."
#endif

// Директива HOLMES_WORKS позволяет включить (true) или выключить (false) вывод пакетов в лог
// Причём отключение вывода пакетов не затронет вывод остальных данных
#define HOLMES_WORKS true

// Уровень логирования для штатных входящих/исходящих пакетов (по умолчанию VERBOSE, чтобы не засорять DEBUG-лог)
#ifndef HOLMES_LOG_LEVEL
#define HOLMES_LOG_LEVEL ESPHOME_LOG_LEVEL_VERBOSE
#endif

// Директива HOLMES_BYTE_FORMAT задаёт формат вывод каждого байта пакета в лог в формате sprintf.
// Для вывода в шестнадцатиричном виде с двумя знаками, задайте "%02X".
// Для вывода в десятичном виде с тремя знаками, задайте "%03d".
#define HOLMES_BYTE_FORMAT "%02X"

// Директива HOLMES_FILTER_LEN обеспечивает фильтрацию вывода пакетов в лог.
// Все корректные пакеты, длина тела которых короче HOLMES_FILTER_LEN, будут проигнорированы.
// Все корректные пакеты, длина тела которых HOLMES_FILTER_LEN и более, попадут в лог.
// Все данные, не являющиеся корректными пакетами, попадут в лог в любом случае. Это нужно для целей отладки.
// В протоколе встречаются пакеты с телом следующей длины: 0, 1, 2, 4, 8, 15, 23
#define HOLMES_FILTER_LEN 0

// Директива HOLMES_DELIMITER позволяет задать разделитель байт при выводе в лог
// Для "классического" вывода задайте " "
// Для вывода "под Excel" задайте ";"
#define HOLMES_DELIMITER " "

// Директивы HOLMES_x_BRACKET_OPEN и HOLMES_x_BRACKET_CLOSE задают открывающую и
// закрывающую скобки для заголовка и CRC.
// Если вместо скобок указать "", то в логе скобок не будет.
#define HOLMES_HEADER_BRACKET_OPEN "["
#define HOLMES_HEADER_BRACKET_CLOSE "]"
#define HOLMES_CRC_BRACKET_OPEN "["
#define HOLMES_CRC_BRACKET_CLOSE "]"

        //****************************************************************************************************************************************************
        //************************************************* Constants for ESPHome integration ****************************************************************
        //****************************************************************************************************************************************************
        class Constants
        {
        public:
            // AUX_AC_FIRMWARE_VERSION is defined by the ESPHome code generator at compile time
            static constexpr const char* AC_FIRMWARE_VERSION = AUX_AC_FIRMWARE_VERSION;

            // custom fan modes
            static constexpr const char* MUTE = "mute";
            static constexpr const char* TURBO = "turbo";

            // custom presets
            static constexpr const char* CLEAN = "Clean";
            static constexpr const char* HEALTH = "Health";
            static constexpr const char* ANTIFUNGUS = "Antifungus";

            /// минимальная и максимальная температура в градусах Цельсия, ограничения самого кондиционера
            static constexpr const float AC_MIN_TEMPERATURE = 16.0;
            static constexpr const float AC_MAX_TEMPERATURE = 32.0;
            /// Target temperature step, Celsius degrees
            static constexpr const float AC_TEMPERATURE_STEP = 0.5;

            /// Minimal and maximal values of invertor power
            // AUX_AC_MIN_INVERTER_POWER_LIMIT and AUX_AC_MAX_INVERTER_POWER_LIMIT are defined by the ESPHome code generator at compile time
            static constexpr const uint8_t AC_MIN_INVERTER_POWER_LIMIT = AUX_AC_MIN_INVERTER_POWER_LIMIT;
            static constexpr const uint8_t AC_MAX_INVERTER_POWER_LIMIT = AUX_AC_MAX_INVERTER_POWER_LIMIT;

            // периодичность опроса кондиционера на предмет изменения состояния
            // изменение параметров с пульта не сообщается в UART, поэтому надо запрашивать состояние, чтобы быть в курсе
            // значение в миллисекундах
            static constexpr const uint32_t AC_STATES_REQUEST_INTERVAL = 7000;

            // таймаут потери связи с кондиционером при отсутствии ping-пакетов (пинг приходит каждые ~3 с)
            static constexpr const uint32_t AC_CONNECTION_TIMEOUT_MS = 30000;

            // границы допустимого диапазона таймаута загрузки пакета
            // таймаут загрузки - через такое количиство миллисекунд конечный автомат перейдет из
            // состояния ACSM_RECEIVING_PACKET в ACSM_IDLE, если пакет не будет загружен
            // По расчетам выходит:
            //      - получение и обработка посимвольно не должна длиться дольше 600 мсек.
            //      - получение и обработка пакетов целиком не должна длиться дольше 150 мсек.
            // Мы будем обрабатывать пакетами, поэтому 150.
            // Растягивать приём пакетов очередью команд нельзя, так как кондиционер иногда посылает
            // информационные пакеты без запроса. Такие пакеты будут рушить последовательность команд,
            // команды будут теряться. От такой коллизии мы не защищены в любом случае. Но чем меньше таймаут,
            // тем меньше шансов на коллизию.
            // Из этих соображений выбраны границы диапазона (_MIN и _MAX значения).
            // AUX_AC_PACKET_TIMEOUT_MAX and AUX_AC_PACKET_TIMEOUT_MIN are defined by the ESPHome code generator at compile time
            static constexpr const uint32_t AC_PACKET_TIMEOUT_MAX = AUX_AC_PACKET_TIMEOUT_MAX;
            static constexpr const uint32_t AC_PACKET_TIMEOUT_MIN = AUX_AC_PACKET_TIMEOUT_MIN;
        };

        //****************************************************************************************************************************************************
        //********************************************************* ОСНОВНЫЕ СТРУКТУРЫ ***********************************************************************
        //****************************************************************************************************************************************************
        class AirCon;

        // состояния конечного автомата компонента
        enum acsm_state : uint8_t
        {
            ACSM_IDLE = 0,         // ничего не делаем, ждем, на что бы среагировать
            ACSM_RECEIVING_PACKET, // находимся в процессе получения пакета, никакие отправки в этом состоянии невозможны
            ACSM_PARSING_PACKET,   // разбираем полученный пакет
            ACSM_SENDING_PACKET,   // отправляем пакет сплиту
        };

// структура пакета описана тут:
// https://github.com/GrKoR/AUX_HVAC_Protocol#packet_structure
#define AC_HEADER_SIZE 8

// стандартно длина пакета не более 34 байт
// но встретилось исключение Royal Clima (как минимум, модель CO-D xxHNI) - у них 35 байт
// поэтому буффер увеличен
#define AC_BUFFER_SIZE 35
#define AC_CRC_SIZE 2
#define AC_MAX_BODY_SIZE (AC_BUFFER_SIZE - AC_HEADER_SIZE - AC_CRC_SIZE)

// типы пакетов
// https://github.com/GrKoR/AUX_HVAC_Protocol#packet_types
#define AC_PTYPE_PING 0x01 // ping-пакет
#define AC_PTYPE_CMD 0x06  // команда сплиту
#define AC_PTYPE_INFO 0x07 // информационный пакет
#define AC_PTYPE_INIT 0x09 // инициирующий пакет
#define AC_PTYPE_UNKN 0x0b // какой-то странный пакет

// типы команд
// смотреть тут: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_type_cmd
#define AC_CMD_SET_PARAMS 0x01   // команда установки параметров кондиционера
#define AC_CMD_STATUS_SMALL 0x11 // маленький пакет статуса кондиционера
#define AC_CMD_STATUS_BIG 0x21   // большой пакет статуса кондиционера
// TODO: Нужно посмотреть, где используется AC_CMD_STATUS_PERIODIC, и изменить логику.
// на сегодня уже известно, что периодически рассылаются команды в диапазоне 0x20..0x2F
#define AC_CMD_STATUS_PERIODIC 0x2C // иногда встречается

// значения байтов в пакетах
#define AC_PACKET_START_BYTE 0xBB // Стартовый байт любого пакета 0xBB, других не встречал
#define AC_PACKET_ANSWER 0x80     // признак ответа wifi-модуля

        // заголовок пакета
        // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_header
        struct __attribute__((packed)) packet_header_t
        {
            uint8_t start_byte = AC_PACKET_START_BYTE;
            uint8_t _unknown1;
            uint8_t packet_type;
            uint8_t wifi;
            uint8_t ping_answer_01;
            uint8_t _unknown2;
            uint8_t body_length;
            uint8_t _unknown3;
        };
        static_assert(sizeof(packet_header_t) == AC_HEADER_SIZE, "packet_header_t size mismatch");

        // CRC пакета
        // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_crc
        union packet_crc_t
        {
            uint16_t crc16;
            uint8_t crc[2];
        };

        // структура пекета[)
        struct packet_t
        {
            uint32_t msec; // значение millis в момент определения корректности пакета
            packet_header_t *header;
            packet_crc_t *crc;
            uint8_t *body;       // указатель на первый байт тела; можно приведением типов указателей обращаться к отдельным битам как к полям соответсвующей структуры
            uint8_t bytesLoaded; // количество загруженных в пакет байт, включая CRC
            uint8_t data[AC_BUFFER_SIZE];
        };

        // тело ответа на пинг
        // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_type_ping
        struct __attribute__((packed)) packet_ping_answer_body_t
        {
            uint8_t byte_1C = 0x1C;
            uint8_t byte_27 = 0x27;
            uint8_t zero1 = 0;
            uint8_t zero2 = 0;
            uint8_t zero3 = 0;
            uint8_t zero4 = 0;
            uint8_t zero5 = 0;
            uint8_t zero6 = 0;
        };
        static_assert(sizeof(packet_ping_answer_body_t) == 8, "packet_ping_answer_body_t size mismatch");

        // тело большого информационного пакета
        // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21
        struct __attribute__((packed)) packet_big_info_body_t
        {
            // байт 0 тела (байт 8 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b08
            uint8_t byte_01 = 0x01;

            // байт 1 тела (байт 9 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b09
            uint8_t cmd_answer;

            // байт 2 тела (байт 10 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b10
            uint8_t reserv20 : 2;
            bool is_inverter_periodic : 1; // флаг периодического пакета инверторного кондиционера
            uint8_t reserv23 : 2;
            bool is_inverter : 1; // флаг инвертора
            uint8_t reserv26 : 2;

            // байт 3 тела (байт 11 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b11
            bool power : 1;
            bool sleep : 1;
            bool v_louver : 1;
            bool h_louver : 1;
            bool louvers_on : 1;
            uint8_t mode : 3;
            //   #define AC_BIG_MASK_MODE  b11100000
            //   enum { AC_BIG_MODE_DRY  = 0x40,
            //          AC_BIG_MODE_COOL = 0x20,
            //          AC_BIG_MODE_HEAT = 0x80,
            //          AC_BIG_MODE_FAN  = 0xC0}
            //   #define AC_BIG_MASK_POWER       b00000001
            //   #define AC_BIG_MASK_LOUVERS_ON  b00010000
            //   #define AC_BIG_MASK_LOUVERS_H   b00000100
            //   #define AC_BIG_MASK_LOUVERS_L   b00001000
            //   #define AC_BIG_MASK_SLEEP       b00000010
            //   #define AC_BIG_MASK_COOL        b00100000

            // байт 4 тела (байт 12 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b12
            uint8_t reserv40 : 4;
            bool needDefrost : 1;
            bool defrostMode : 1;
            bool reserv46 : 1;
            bool clean : 1;
            // Для кондея старт-стоп
            //    x xx
            // C5 1100 0101
            // C4 1100 0100
            // 85 1000 0101
            // 84 1000 0100
            // 3D 0011 1101
            // 3C 0011 1100
            // 25 0010 0101
            // 24 0010 0100
            //  5 0000 0101
            //  4 0000 0100

            // байт 5 тела (байт 13 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b13
            uint8_t realFanSpeed : 3; // реальная (не заданная) скорость вентилятора
            uint8_t reserv53 : 5;
            // в дежурных пакетах тут похоже что-то другое

            // байт 6 тела (байт 14 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b14

            bool reserv60 : 1;
            uint8_t fanPWM : 7; // ШИМ вентилятора

            // байт 7 тела (байт 15 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b15
            uint8_t ambient_temperature_int;

            // байт 8 тела (байт 16 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b16
            uint8_t zero3; // не расшифрован, у кого-то всегда 0x00, у кого-то повторяет значение байта 17 пакета. Непонятно.

            // байт 9 тела (байт 17 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b17
            uint8_t in_temperature_int; // какая-то температура, детали см. в описании на гитхабе

            // байт 10 тела (байт 18 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b18
            uint8_t zero4; // не расшифрован

            // байт 11 тела (байт 19 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b19
            uint8_t zero5; // всегда 0x00 или 0x64

            // байт 12 тела (байт 20 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b20
            uint8_t outdoor_temperature; // Внешняя температура; формула T - 0x20

            // байт 13 тела (байт 21 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b21
            uint8_t out_temperature_int; // похоже на температуру обратки, T - 0x20

            // байт 14 тела (байт 22 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b22
            uint8_t compressor_temperature_int; // от режима не зависит, растет при включении инвертора; температура двигателя?

            // байт 15 тела (байт 23 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b23
            uint8_t zero9; // не расшифрован, подробнее в описании

            // байт 16 тела (байт 24 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b24
            uint8_t inverter_power; // мощность инвертора (от 0 до 100) в %

            // байт 17 тела (байт 25 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b25
            uint8_t zero11; // не расшифрован, подробнее в описании.

            // байт 18 тела (байт 26 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b26
            uint8_t zero12; // не расшифрован, подробнее в описании.

            // байт 19 тела (байт 27 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b27
            uint8_t zero13; // не расшифрован, подробнее в описании.

            // байт 20 тела (байт 28 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b28
            uint8_t zero14; // не расшифрован, подробнее в описании.

            // байт 21 тела (байт 29 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b29
            uint8_t zero15; // всегда 0x00

            // байт 22 тела (байт 30 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b30
            uint8_t zero16; // всегда 0x00

            // байт 23 тела (байт 31 пакета)
            // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_21_b31
            uint8_t ambient_temperature_frac : 4; // дробная часть комнатной температуры воздуха с датчика на внутреннем блоке сплит-системы
            uint8_t reserv234 : 1;
            bool unknown : 1; // для `Royal Clima 18HNI` в этом бите `1`. Не понятно, что это значит. У других сплитов такое не встречалось.
            uint8_t reserv236 : 2;
        };
        static_assert(sizeof(packet_big_info_body_t) == 24, "packet_big_info_body_t size mismatch");

        // тело малого информационного пакета
        // https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11
        struct __attribute__((packed)) packet_small_info_body_t
        {
            // байт 8 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b08
            uint8_t byte_01;

            // байт 9 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b09
            uint8_t cmd_answer;

            // байт 10 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b10
            // uint8_t target_temp_int_and_v_louver;
            uint8_t v_louver : 3;
            uint8_t target_temp_int : 5;

            // байт 11 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b11
            uint8_t h_louver;

            // байт 12 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b12
            // uint8_t target_temp_frac;
            uint8_t ir_timer : 6;
            bool reserv126 : 1;
            bool target_temp_frac_bool : 1;

            // байт 13 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b13
            uint8_t fan_speed;

            // байт 14 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b14
            uint8_t fan_turbo_and_mute;

            // байт 15 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b15
            uint8_t mode;

            // байт 16 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b16
            uint8_t zero1; // всегда 0x00

            // байт 17 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b17
            uint8_t zero2; // всегда 0x00

            // байт 18 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b18
            uint8_t status;

            // байт 19 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b19
            uint8_t zero3; // всегда 0x00

            // байт 20 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b20
            uint8_t display_and_mildew;

            // байт 21 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b21
            uint8_t inverter_power_limitation_value : 7;
            bool inverter_power_limitation_enable : 1;

            // байт 22 пакета: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b22
            uint8_t target_temp_frac_dec;
        };
        static_assert(sizeof(packet_small_info_body_t) == 15, "packet_small_info_body_t size mismatch");

//****************************************************************************************************************************************************
//*************************************************** ПАРАМЕТРЫ РАБОТЫ КОНДИЦИОНЕРА ******************************************************************
//****************************************************************************************************************************************************
// для всех параметров ниже вариант X_UNTOUCHED = 0xFF означает, что этот параметр команды должен остаться тот, который уже установлен

// питание кондиционера
#define AC_POWER_MASK 0b00100000
        enum ac_power : uint8_t
        {
            AC_POWER_OFF = 0x00,
            AC_POWER_ON = 0x20,
            AC_POWER_UNTOUCHED = 0xFF
        };

// режим очистки кондиционера, включается (или должен включаться) при AC_POWER_OFF
#define AC_CLEAN_MASK 0b00000100
        enum ac_clean : uint8_t
        {
            AC_CLEAN_OFF = 0x00,
            AC_CLEAN_ON = 0x04,
            AC_CLEAN_UNTOUCHED = 0xFF
        };

// для включения ионизатора нужно установить второй бит в байте
// по результату этот бит останется установленным, но кондиционер еще и установит первый бит
#define AC_HEALTH_MASK 0b00000010
        enum ac_health : uint8_t
        {
            AC_HEALTH_OFF = 0x00,
            AC_HEALTH_ON = 0x02,
            AC_HEALTH_UNTOUCHED = 0xFF
        };

// Статус ионизатора. Если бит поднят, то обнаружена ошибка ключения ионизатора
#define AC_HEALTH_STATUS_MASK 0b00000001
        enum ac_health_status : uint8_t
        {
            AC_HEALTH_STATUS_OFF = 0x00,
            AC_HEALTH_STATUS_ON = 0x01,
            AC_HEALTH_STATUS_UNTOUCHED = 0xFF
        };

// целевая температура
#define AC_TEMP_TARGET_INT_PART_MASK 0b11111000
#define AC_TEMP_TARGET_FRAC_PART_MASK 0b10000000

// задержка отключения кондиционера
#define AC_TIMER_MINUTES_MASK 0b00111111
#define AC_TIMER_HOURS_MASK 0b00011111

// Temperature unit of measurement
// Air conditioner works with Celsius but can convert it to Fahrenheit for display on the LED screen.
#define AC_TEMPERATURE_UNIT_MASK 0b00000010
        enum ac_temperature_unit : uint8_t
        {
            AC_TEMPERATURE_UNIT_CELSIUS = 0x00,
            AC_TEMPERATURE_UNIT_FAHRENHEIT = 0x02,
            AC_TEMPERATURE_UNIT_UNTOUCHED = 0xFF
        };

// включение таймера сна
#define AC_TIMER_MASK 0b01000000
        enum ac_timer : uint8_t
        {
            AC_TIMER_OFF = 0x00,
            AC_TIMER_ON = 0x40,
            AC_TIMER_UNTOUCHED = 0xFF
        };

// основные режимы работы кондиционера
#define AC_MODE_MASK 0b11100000
        enum ac_mode : uint8_t
        {
            AC_MODE_AUTO = 0x00,
            AC_MODE_COOL = 0x20,
            AC_MODE_DRY = 0x40,
            AC_MODE_HEAT = 0x80,
            AC_MODE_FAN = 0xC0,
            AC_MODE_UNTOUCHED = 0xFF
        };

// Ночной режим (SLEEP). Комбинируется только с режимами COOL и HEAT. Автоматически выключается через 7 часов.
// COOL: температура +1 градус через час, еще через час дополнительные +1 градус, дальше не меняется.
// HEAT: температура -2 градуса через час, еще через час дополнительные -2 градуса, дальше не меняется.
// Восстанавливается ли температура через 7 часов при отключении режима - не понятно.
#define AC_SLEEP_MASK 0b00000100
        enum ac_sleep : uint8_t
        {
            AC_SLEEP_OFF = 0x00,
            AC_SLEEP_ON = 0x04,
            AC_SLEEP_UNTOUCHED = 0xFF
        };

// Вертикальные жалюзи. В протоколе зашита возможность двигать ими по всякому, но должна быть такая возможность на уровне железа.
#define AC_LOUVERV_MASK 0b00000111
        enum ac_louver_V : uint8_t
        {
            AC_LOUVERV_SWING_UPDOWN = 0x00,
            AC_LOUVERV_SWING_TOP = 0x01,
            AC_LOUVERV_SWING_MIDDLE_ABOVE = 0x02,
            AC_LOUVERV_SWING_MIDDLE = 0x03,
            AC_LOUVERV_SWING_MIDDLE_BELOW = 0x04,
            AC_LOUVERV_SWING_BOTTOM = 0x05,
            // 0x06 ничего не даёт, протестировано
            AC_LOUVERV_OFF = 0x07,
            AC_LOUVERV_UNTOUCHED = 0xFF
        };

// Горизонтальные жалюзи. В протоколе зашита возможность двигать ими по всякому, но должна быть такая возможность на уровне железа.
// горизонтальные жалюзи выставлять в определенное положение не вышло, протестировано.
#define AC_LOUVERH_MASK 0b11100000
        enum ac_louver_H : uint8_t
        {
            AC_LOUVERH_SWING_LEFTRIGHT = 0x00,
            AC_LOUVERH_OFF_AUX = 0x20,         // 0b00100000
            AC_LOUVERH_OFF_ALTERNATIVE = 0xE0, // 0b11100000 - по коду везде кроме проверок использую его, так как у него все три бита в 1
            AC_LOUVERH_UNTOUCHED = 0xFF
        };

        struct ac_louver
        {
            ac_louver_H louver_h;
            ac_louver_V louver_v;
        };

// скорость вентилятора
#define AC_FANSPEED_MASK 0b11100000
        enum ac_fanspeed : uint8_t
        {
            AC_FANSPEED_HIGH = 0x20,
            AC_FANSPEED_MEDIUM = 0x40,
            AC_FANSPEED_LOW = 0x60,
            AC_FANSPEED_AUTO = 0xA0,
            AC_FANSPEED_UNTOUCHED = 0xFF
        };

// TURBO работает только в режимах COOL и HEAT
#define AC_FANTURBO_MASK 0b01000000
        enum ac_fanturbo : uint8_t
        {
            AC_FANTURBO_OFF = 0x00,
            AC_FANTURBO_ON = 0x40,
            AC_FANTURBO_UNTOUCHED = 0xFF
        };

// MUTE работает только в режиме FAN. В режиме COOL кондей команду принимает, но MUTE не устанавливается
#define AC_FANMUTE_MASK 0b10000000
        enum ac_fanmute : uint8_t
        {
            AC_FANMUTE_OFF = 0x00,
            AC_FANMUTE_ON = 0x80,
            AC_FANMUTE_UNTOUCHED = 0xFF
        };

        // реальная скорость вентилятора
        enum ac_realFan : uint8_t
        {
            AC_REAL_FAN_OFF = 0x00,
            AC_REAL_FAN_MUTE = 0x01,
            AC_REAL_FAN_LOW = 0x02,
            AC_REAL_FAN_MID = 0x04,
            AC_REAL_FAN_HIGH = 0x06,
            AC_REAL_FAN_TURBO = 0x07,
            AC_REAL_FAN_UNTOUCHED = 0xFF
        };

// включение-выключение дисплея на корпусе внутреннего блока
#define AC_DISPLAY_MASK 0b00010000
        enum ac_display : uint8_t
        {
            AC_DISPLAY_OFF = 0x00,
            AC_DISPLAY_ON = 0x10,
            AC_DISPLAY_UNTOUCHED = 0xFF
        };

// включение-выключение функции "Антиплесень".
// По факту: после выключения сплита он оставляет минут на 5 открытые жалюзи и глушит вентилятор. Уличный блок при этом гудит и тарахтит.
// Возможно, прогревается теплообменник для высыхания. Через некоторое время внешний блок замолкает и сплит закрывает жалюзи.
#define AC_MILDEW_MASK 0b00001000
        enum ac_mildew : uint8_t
        {
            AC_MILDEW_OFF = 0x00,
            AC_MILDEW_ON = 0x08,
            AC_MILDEW_UNTOUCHED = 0xFF
        };

// маска счетчика минут прошедших с последней команды
// https://github.com/GrKoR/AUX_HVAC_Protocol#packet_cmd_11_b12
// GK: define убрал, т.к. считаю, что сбрасывать счетчик не надо.
// #define AC_MIN_COUNTER_MASK     0b00111111

// включение-выключение функции "Ограничение мощности".
#define AC_POWLIMSTAT_MASK 0b10000000
        enum ac_powLim_state : uint8_t
        {
            AC_POWLIMSTAT_OFF = 0x00,
            AC_POWLIMSTAT_ON = 0x80,
            AC_POWLIMSTAT_UNTOUCHED = 0xFF
        };

// маски ограничения мощности для инверторного кондиционера
#define AC_POWLIMVAL_MASK 0b01111111
#define AC_POWLIMVAL_UNTOUCHED 0xFF

        // положение вертикальных жалюзи для фронтенда
        enum ac_vlouver_frontend : uint8_t
        {
            AC_VLOUVER_FRONTEND_SWING = 0x00,
            AC_VLOUVER_FRONTEND_STOP = 0x01,
            AC_VLOUVER_FRONTEND_TOP = 0x02,
            AC_VLOUVER_FRONTEND_MIDDLE_ABOVE = 0x03,
            AC_VLOUVER_FRONTEND_MIDDLE = 0x04,
            AC_VLOUVER_FRONTEND_MIDDLE_BELOW = 0x05,
            AC_VLOUVER_FRONTEND_BOTTOM = 0x06,
        };

/** команда для кондиционера
 *
 * ВАЖНО! В коде используется копирование команд простым присваиванием.
 * Если в структуру будут введены указатели, то копирование надо будет изменить!
 */


        //*****************************************************************************

        struct ac_command_t
        {
            float temp_target;
            ac_power power;
            ac_clean clean;
            ac_health health;
            ac_mode mode;
            ac_temperature_unit t_unit;
            ac_sleep sleep;
            ac_louver louver;
            ac_fanspeed fanSpeed;
            ac_fanturbo fanTurbo;
            ac_fanmute fanMute;
            ac_display display;
            ac_mildew mildew;
            ac_timer timer;
            uint8_t timer_hours;
            uint8_t timer_minutes;
            bool temp_target_matter;
            ac_health_status health_status;
            float temp_ambient;              // внутренняя температура
            int16_t temp_outdoor;            // внешняя температура
            int16_t temp_inbound;            // температура входящая
            int16_t temp_outbound;           // температура исходящая
            int16_t temp_compressor;         // температура компрессора
            ac_realFan realFanSpeed;         // текущая скорость вентилятора
            uint8_t inverter_power;          // мощность инвертора
            bool defrost;                    // режим разморозки внешнего блока (накопление тепла + прогрев испарителя)
            ac_powLim_state power_lim_state; // статус ограничения мощности инвертора
            uint8_t power_lim_value;         // значение ограничения мощности инвертора
        };

        typedef ac_command_t ac_state_t; // текущее состояние параметров кондея можно хранить в таком же формате, как и комманды

//****************************************************************************************************************************************************
//************************************************ КОНЕЦ ПАРАМЕТРОВ РАБОТЫ КОНДИЦИОНЕРА **************************************************************
//****************************************************************************************************************************************************

/*****************************************************************************************************************************************************
 *                                      структуры и типы для последовательности команд
 *****************************************************************************************************************************************************
 *
 * Последовательность команд позволяет выполнить несколько последовательных команд с контролем получаемых в ответ пакетов.
 * Если требуется, в получаемых в ответ пакетах можно контролировать значение любых байт.
 * Для входящего пакета байт, значение которого не проверяется, должен быть установлен в AC_SEQUENCE_ANY_BYTE.
 * Контроль возможен только для входящих пакетов, исходящие отправляются "как есть".
 *
 * Для исходящих пакетов значения CRC могут не рассчитываться, контрольная сумма будет рассчитана автоматически.
 * Для входящих пакетов значение CRC также можно не рассчитывать, установив байты CRC в AC_SEQUENCE_ANY_BYTE,
 * так как контроль CRC для получаемых пакетов выполняется автоматически при получении.
 *
 * Для входящих пакетов в последовательности можно указать таймаут. Если таймаут равен 0, то используется значение AC_SEQUENCE_DEFAULT_TIMEOUT.
 * Если в течение указанного времени подходящий пакет не будет получен, то последовательность прерывается с ошибкой.
 * Пинг-пакеты в последовательности игнорируются.
 *
 * Пауза в последовательности задается значением timeout элемента AC_DELAY. Никакие другие параметры такого элемента можно не заполнять.
 *
 **/
// максимальная длина кольцевого буфера последовательности команд
#define AC_SEQUENCE_MAX_LEN 24

// дефолтный таймаут входящего пакета в миллисекундах
// если для входящего пакета в последовательности указан таймаут 0, то используется значение по-умолчанию
// если нужный пакет не поступил в течение указанного времени, то последовательность прерывается с ошибкой
#define AC_SEQUENCE_DEFAULT_TIMEOUT 580 // Brokly: пришлось увеличить с 500 до 580

        enum sequence_item_type_t : uint8_t
        {
            AC_SIT_NONE = 0x00,  // пустой элемент последовательности
            AC_SIT_DELAY = 0x01, // пауза в последовательности на нужное количество миллисекунд
            AC_SIT_FUNC = 0x02   // рабочий элемент последовательности
        };

        /** элемент последовательности
         *  Поля item_type, func, timeout и cmd задают параметры выполнения шага последовательности.
         *  Поля msec и started заполняются движком при обработке последовательности.
         **/
        struct sequence_item_t
        {
            sequence_item_type_t item_type; // тип элемента последовательности
            bool (AirCon::*func)();         // указатель на функцию, отрабатывающую шаг последовательности
            uint16_t timeout;               // допустимый таймаут в ожидании пакета (применим только для входящих пакетов)
            ac_command_t cmd;               // новое состояние сплита, нужно для передачи кондиционеру команд
            //******* поля ниже заполняются функциями обработки последовательности ***********
            uint32_t msec;                  // время старта текущего шага последовательности (для входящего пакета и паузы)
            bool started;                   // флаг запуска шага (вместо проверки msec == 0, безопасен при переполнении millis())
            uint8_t group_id;               // идентификатор транзакции для изолированной отмены при ошибке/таймауте
            uint8_t retries_left;           // оставшееся число автоматических повторов для SET_PARAMS
        };
        /*****************************************************************************************************************************************************/

        class AirCon : public esphome::Component, public esphome::climate::Climate, public esphome::uart::UARTDevice
        {
        private:

            // время последнего запроса статуса у кондея
            uint32_t _dataMillis;
            // периодичность обновления статуса кондея, по дефолту AC_STATES_REQUEST_INTERVAL
            uint32_t _update_period = Constants::AC_STATES_REQUEST_INTERVAL;

            // надо ли отображать текущий режим работы внешнего блока
            // в режиме нагрева, например, кондиционер может как греть воздух, так и работать в режиме вентилятора, если целевая темпреатура достигнута
            // по дефолту показываем
            bool _show_action = true;

            // как отрабатывается включание-выключение дисплея.
            // если тут false, то 1 в соответствующем бите включает дисплей, а 0 выключает.
            // если тут true, то 1 потушит дисплей, а 0 включит.
            bool _display_inverted = false;

            // in optimistic mode, the entity states are updated immediately after receiving a command
            // from Home Assistant/ESPHome
            bool _optimistic = true;

            // флаг типа кондиционера. инвертор - true,  ON/OFF - false, начальная установка false
            // в таком режиме точность и скорость определения реального состояния системы для инвертора,
            // будет работать, но будет ниже, переменная устанавливается при первом получении большого пакета;
            // если эта переменная установлена, то режим работы не инверторного кондиционера будет распознаваться
            // как "в простое" (IDLE)
            bool _is_inverter = false;
            bool _has_small_status = false;
            bool _has_big_status = false;
            uint32_t _timer_inv_ms = 0;

            struct ClimateStateSnapshot
            {
                bool valid{false};
                ClimateMode mode{climate::CLIMATE_MODE_OFF};
                climate::ClimateAction action{climate::CLIMATE_ACTION_IDLE};
                optional<ClimateFanMode> fan_mode{};
                std::string custom_fan_mode{};
                optional<ClimatePreset> preset{};
                std::string custom_preset{};
                ClimateSwingMode swing_mode{climate::CLIMATE_SWING_OFF};
                float target_temperature{NAN};
                float current_temperature{NAN};
            };
            ClimateStateSnapshot _last_published_climate{};

            ClimateModeMask _supported_modes{};
            ClimateSwingModeMask _supported_swing_modes{};
            ClimatePresetMask _supported_presets{};
            std::vector<const char *> _supported_custom_fan_modes{};
            std::vector<const char *> _supported_custom_presets{};

            // The capabilities of the climate device
            // Шаблон параметров отображения виджета
            esphome::climate::ClimateTraits _traits;

            // состояние конечного автомата
            acsm_state _ac_state = ACSM_IDLE;

            // текущее состояние задаваемых пользователем параметров системы
            ac_state_t _current_ac_state;

            // флаг обмена пакетами с кондиционером (если проходят пинги, значит есть коннект)
            bool _has_connection = false;
            uint32_t _last_ping_ms = 0;
            uint32_t _connection_timeout_ms = Constants::AC_CONNECTION_TIMEOUT_MS;
            bool _packet_logging = false;

            // входящий и исходящий пакеты
            packet_t _inPacket;
            packet_t _outPacket;
            // отдельный буфер для ответа на пинг, чтобы не затирать ожидающий отправки командный пакет
            packet_t _pingReplyPacket;

            // пакет для тестирования всякой фигни
            packet_t _outTestPacket;

            // таймаут загрузки пакета, по дефолту минимальный
            uint32_t _packet_timeout = Constants::AC_PACKET_TIMEOUT_MIN;

            // нормализация показаний температуры, приведение в диапазон
            float _temp_target_normalise(float temp);

            // нормализация лимита ограничения мощности инвертора, приведение в диапазон
            uint8_t _power_limitation_value_normalise(uint8_t power_limitation_value);

            // кольцевой буфер последовательности команд
            sequence_item_t _sequence[AC_SEQUENCE_MAX_LEN];
            uint8_t _sequence_head = 0;
            uint8_t _sequence_count = 0;
            uint8_t _next_group_id = 0;
            // копия последнего отправленного пакета команды для проверки CRC в ответе
            packet_t _last_sent_cmd_packet;
            // состояние активной команды SET_PARAMS для однократного автоповтора при сбое/таймауте
            ac_command_t _in_flight_cmd;
            uint8_t _in_flight_cmd_group_id = 0;
            uint8_t _in_flight_cmd_retries_left = 0;

            // флаг успешного выполнения стартовой последовательности команд
            bool _startupSequenceComplete = false;

            // выделяет ненулевой идентификатор транзакции последовательности
            uint8_t _allocSequenceGroup();

            // очистка одного элемента последовательности
            void _clearSequenceItem(sequence_item_t &item);

            // очистка последовательности команд
            void _clearSequence();

            // завершает текущий шаг и сдвигает голову кольцевого буфера
            void _advanceSequenceStep();

            // удаляет только текущую транзакцию (group_id), сохраняя последующие команды в очереди
            void _dropCurrentSequenceGroup();

            // проверяет, есть ли свободные шаги в последовательности команд
            bool _hasFreeSequenceStep() const;

            // возвращает количество свободных шагов в последовательности
            uint8_t _getFreeSequenceSpace() const;

            // добавляет шаг в последовательность команд
            // возвращает false, если не нашлось места для шага
            bool _addSequenceStep(const sequence_item_type_t item_type, bool (AirCon::*func)() = nullptr, const ac_command_t *cmd = nullptr, uint16_t timeout = AC_SEQUENCE_DEFAULT_TIMEOUT, uint8_t group_id = 0, uint8_t retries_left = 0);

            // добавляет в последовательность шаг с задержкой
            bool _addSequenceDelayStep(uint16_t timeout, uint8_t group_id = 0);

            // добавляет в последовательность функциональный шаг
            bool _addSequenceFuncStep(bool (AirCon::*func)(), const ac_command_t *cmd = nullptr, uint16_t timeout = AC_SEQUENCE_DEFAULT_TIMEOUT, uint8_t group_id = 0, uint8_t retries_left = 0);

            // внутренние хелперы добавления шагов статуса и команды в заданную группу транзакции
            bool _enqueueStatusSmall(uint8_t group_id);
            bool _enqueueStatusBig(uint8_t group_id);
            bool _enqueueCommandSequence(const ac_command_t *cmd, uint8_t retries_left);

            // выполняет всю логику очередного шага последовательности команд
            void _doSequence();

            // заполняет структуру команды нейтральными значениями
            void _clearCommand(ac_command_t *cmd);

            // объединяет не-UNTOUCHED поля новой команды src поверх ожидающей команды dst
            static void _mergeCommand(ac_command_t &dst, const ac_command_t &src);

            // очистка буфера размером AC_BUFFER_SIZE
            void _clearBuffer(uint8_t *buf);

            // очистка структуры пакета по указателю
            void _clearPacket(packet_t *pckt);

            // очистка входящего пакета
            void _clearInPacket();

            // очистка пакета ответа на пинг
            void _clearPingReplyPacket();

            // очистка исходящего пакета
            void _clearOutPacket();

            // копирует пакет из одной структуры в другую с корректным переносом указателей на заголовки и т.п.
            bool _copyPacket(packet_t *dest, packet_t *src);

            // устанавливает состояние конечного автомата
            // можно и напрямую устанавливать переменную, но для целей отладки лучше так
            void _setStateMachineState(acsm_state state = ACSM_IDLE);

            // состояние конечного автомата: IDLE
            void _doIdleState();

            // состояние конечного автомата: ACSM_RECEIVING_PACKET
            void _doReceivingPacketState();

            // состояние конечного автомата: ACSM_PARSING_PACKET
            void _doParsingPacket();

            // состояние конечного автомата: ACSM_SENDING_PACKET
            void _doSendingPacketState();

            /** выводим данные пакета в лог для отладки без выделений памяти в куче
             *
             * dbgLevel - уровень сообщения, определен в ESPHome. За счет его использования можно из ESPHome управлять полнотой сведений в логе.
             * packet - указатель на пакет для вывода;
             *          если указатель на crc равен nullptr или первый байт в буфере не AC_PACKET_START_BYTE, то считаем, что передан битый пакет
             *          или не пакет вовсе. Для такого выводим только массив байт.
             *          Для нормального пакета данные выводятся с форматированием.
             * line - строка, на которой произошел вызов (удобно при отладке)
             **/
            void _debugPrintPacket(const packet_t *packet, uint8_t dbgLevel = ESPHOME_LOG_LEVEL_DEBUG, unsigned int line = __LINE__);

            /** расчет CRC16 для блока данных data длиной len
             *      data    - данные для расчета CRC16, указатель на массив байт
             *      len     - длина блока данных для расчета, в байтах
             *
             * возвращаем uint16_t CRC16
             **/
            uint16_t _CRC16(const uint8_t *data, uint8_t len);

            // расчитываем CRC16 и заполняем эти данные в структуре пакета
            void _setCRC16(packet_t *pack = nullptr);

            // проверяет CRC пакета по указателю
            bool _checkCRC(packet_t *pack = nullptr);

            // заполняет пакет по ссылке командой запроса маленького пакета статуса
            void _fillStatusSmall(packet_t *pack = nullptr);

            // заполняет пакет по ссылке командой запроса большого пакета статуса
            void _fillStatusBig(packet_t *pack = nullptr);

            // вспомогательная функция для заполнения полей тела пакета без расчёта CRC и без изменения cmd
            void _applyCommandToPacket(packet_t *pack, const ac_state_t *cmd);

            /** заполняет пакет по ссылке командой установки параметров
             *
             * указатель на пакет может отсутствовать, тогда заполняется _outPacket
             * указатель на команду также может отсутствовать, тогда используется текущее состояние из _current_ac_state
             * все *__UNTOUCHED параметры заполняются из _current_ac_state
             **/
            void _fillSetCommand(bool clrPacket = false, packet_t *pack = nullptr, const ac_state_t *cmd = nullptr);

            // отправка запроса на маленький статусный пакет
            bool sq_requestSmallStatus();

            // проверяет, является ли пакет несанкционированным периодическим статусом (0x20..0x2F кроме 0x21)
            bool _isUnsolicitedPeriodicPacket(const packet_t &pkt) const;

            // проверка ответа на запрос маленького статусного пакета
            bool sq_controlSmallStatus();

            // отправка запроса на большой статусный пакет
            bool sq_requestBigStatus();

            // проверка ответа на запрос большого статусного пакета
            bool sq_controlBigStatus();

            // отправка запроса на выполнение команды
            bool sq_requestDoCommand();

            // проверка ответа на выполнение команды
            bool sq_controlDoCommand();

            // отправка запроса с тестовым пакетом
            bool sq_requestTestPacket();

            // сенсоры, отображающие параметры сплита
            esphome::sensor::Sensor *sensor_indoor_temperature_ = nullptr;
            esphome::sensor::Sensor *sensor_outdoor_temperature_ = nullptr;
            esphome::sensor::Sensor *sensor_inbound_temperature_ = nullptr;
            esphome::sensor::Sensor *sensor_outbound_temperature_ = nullptr;
            esphome::sensor::Sensor *sensor_compressor_temperature_ = nullptr;
            esphome::sensor::Sensor *sensor_inverter_power_ = nullptr;
            esphome::sensor::Sensor *sensor_vlouver_state_ = nullptr;
            esphome::binary_sensor::BinarySensor *sensor_display_ = nullptr;
            esphome::binary_sensor::BinarySensor *sensor_defrost_ = nullptr;
            esphome::text_sensor::TextSensor *sensor_preset_reporter_ = nullptr;
            esphome::sensor::Sensor *sensor_actual_fan_speed_ = nullptr;
            esphome::sensor::Sensor *sensor_inverter_power_limit_value_ = nullptr;

            // Custom fan speed percentages (-1 means use auto-calculated default)
            int8_t fan_speed_off_percent_ = -1;
            int8_t fan_speed_mute_percent_ = -1;
            int8_t fan_speed_low_percent_ = -1;
            int8_t fan_speed_mid_percent_ = -1;
            int8_t fan_speed_high_percent_ = -1;
            int8_t fan_speed_turbo_percent_ = -1;
            esphome::binary_sensor::BinarySensor *sensor_inverter_power_limit_state_ = nullptr;
            esphome::binary_sensor::BinarySensor *sensor_connection_state_ = nullptr;
#ifdef USE_SWITCH
            esphome::switch_::Switch *switch_display_ = nullptr;
            esphome::switch_::Switch *switch_power_limit_ = nullptr;
            esphome::switch_::Switch *switch_health_ = nullptr;
            esphome::switch_::Switch *switch_antifungus_ = nullptr;
            esphome::switch_::Switch *switch_clean_ = nullptr;
            bool switch_display_published_ = false;
            bool switch_power_limit_published_ = false;
            bool switch_health_published_ = false;
            bool switch_antifungus_published_ = false;
            bool switch_clean_published_ = false;
#endif
#ifdef USE_SELECT
            esphome::select::Select *select_vlouver_ = nullptr;
#endif
#ifdef USE_NUMBER
            esphome::number::Number *number_power_limit_ = nullptr;
#endif

            // загружает на выполнение последовательность команд на включение/выключение табло с температурой
            bool _displaySequence(ac_display dsp = AC_DISPLAY_ON);


        public:
            // инициализация объекта
            void initAC(esphome::uart::UARTComponent *parent = nullptr);

            float get_setup_priority() const override { return esphome::setup_priority::DATA; }

            void set_indoor_temperature_sensor(sensor::Sensor *temperature_sensor) { sensor_indoor_temperature_ = temperature_sensor; }
            void set_outdoor_temperature_sensor(sensor::Sensor *temperature_sensor) { sensor_outdoor_temperature_ = temperature_sensor; }
            void set_inbound_temperature_sensor(sensor::Sensor *temperature_sensor) { sensor_inbound_temperature_ = temperature_sensor; }
            void set_outbound_temperature_sensor(sensor::Sensor *temperature_sensor) { sensor_outbound_temperature_ = temperature_sensor; }
            void set_compressor_temperature_sensor(sensor::Sensor *temperature_sensor) { sensor_compressor_temperature_ = temperature_sensor; }
            void set_vlouver_state_sensor(sensor::Sensor *vlouver_state_sensor) { sensor_vlouver_state_ = vlouver_state_sensor; }
            void set_defrost_state(binary_sensor::BinarySensor *defrost_state_sensor) { sensor_defrost_ = defrost_state_sensor; }
            void set_display_sensor(binary_sensor::BinarySensor *display_sensor) { sensor_display_ = display_sensor; }
            void set_inverter_power_sensor(sensor::Sensor *inverter_power_sensor) { sensor_inverter_power_ = inverter_power_sensor; }
            void set_preset_reporter_sensor(text_sensor::TextSensor *preset_reporter_sensor) { sensor_preset_reporter_ = preset_reporter_sensor; }
            void set_actual_fan_speed_sensor(sensor::Sensor *actual_fan_speed_sensor) { sensor_actual_fan_speed_ = actual_fan_speed_sensor; }
            void set_inverter_power_limit_value_sensor(sensor::Sensor *inverter_power_limit_value_sensor) { sensor_inverter_power_limit_value_ = inverter_power_limit_value_sensor; }

            // Fan speed percentage setters
            void set_fan_speed_off_percent(int8_t percent) { fan_speed_off_percent_ = percent; }
            void set_fan_speed_mute_percent(int8_t percent) { fan_speed_mute_percent_ = percent; }
            void set_fan_speed_low_percent(int8_t percent) { fan_speed_low_percent_ = percent; }
            void set_fan_speed_mid_percent(int8_t percent) { fan_speed_mid_percent_ = percent; }
            void set_fan_speed_high_percent(int8_t percent) { fan_speed_high_percent_ = percent; }
            void set_fan_speed_turbo_percent(int8_t percent) { fan_speed_turbo_percent_ = percent; }
            void set_inverter_power_limit_state_sensor(binary_sensor::BinarySensor *inverter_power_limit_state_sensor) { sensor_inverter_power_limit_state_ = inverter_power_limit_state_sensor; }
            void set_connection_state_sensor(binary_sensor::BinarySensor *connection_state_sensor) { sensor_connection_state_ = connection_state_sensor; }
#ifdef USE_SWITCH
            void set_display_switch(switch_::Switch *sw) { switch_display_ = sw; }
            void set_power_limit_switch(switch_::Switch *sw) { switch_power_limit_ = sw; }
            void set_health_switch(switch_::Switch *sw) { switch_health_ = sw; }
            void set_antifungus_switch(switch_::Switch *sw) { switch_antifungus_ = sw; }
            void set_clean_switch(switch_::Switch *sw) { switch_clean_ = sw; }
#endif
#ifdef USE_SELECT
            void set_vlouver_select(select::Select *sel) { select_vlouver_ = sel; }
#endif
#ifdef USE_NUMBER
            void set_power_limit_number(number::Number *num) { number_power_limit_ = num; }
#endif

            bool get_hw_initialized() const { return this->parent_ != nullptr; };
            bool get_has_connection() const { return _has_connection; };

            // --- Helper functions for consistent louver interpretation ---
            // Some AUX-based models use 0x20 for "horizontal off", while others (e.g., ROVEX, Royal Clima) use 0xE0.
            // These helpers normalize those differences so swing detection stays consistent.
            // Keeping both encodings here replaces the old workaround that caused HA to jump back to OFF
            // when horizontal was swinging and vertical was fixed.

            static inline bool is_h_off(uint8_t h);
            static inline bool is_h_swing(uint8_t h);
            static inline bool is_v_swing(uint8_t v);

            // Convert real fan speed enum to percentage (0-100%)
            // Uses custom percentages if configured, otherwise calculates defaults based on
            // which custom_fan_modes are enabled (MUTE and/or TURBO):
            // - Neither:    OFF=0%, LOW=33%, MID=67%, HIGH=100%
            // - MUTE only:  OFF=0%, MUTE=25%, LOW=50%, MID=75%, HIGH=100%
            // - TURBO only: OFF=0%, LOW=25%, MID=50%, HIGH=75%, TURBO=100%
            // - Both:       OFF=0%, MUTE=20%, LOW=40%, MID=60%, HIGH=80%, TURBO=100%
            inline float actual_fan_speed_to_percent(ac_realFan speed);

            // возвращает, есть ли елементы в последовательности команд
            bool hasSequence() const;

            // публикует значение сенсора только при первом получении или фактическом изменении
            void _publish_climate_if_changed();
            static void _publish_sensor_if_changed(esphome::sensor::Sensor *s, float value);

            static void _publish_binary_if_changed(esphome::binary_sensor::BinarySensor *s, bool value);

            static void _publish_text_if_changed(esphome::text_sensor::TextSensor *s, const std::string &value);

            // вызывается для публикации нового состояния кондиционера
            void stateChanged();

            // публикуем все состояния сенсоров и сплита (только при наличии данных и фактическом изменении)
            void publish_all_states();

            // вывод в дебаг текущей конфигурации компонента
            void dump_config() override;

            // вызывается пользователем из интерфейса ESPHome или Home Assistant
            void control(const esphome::climate::ClimateCall &call) override;

            // как оказалось сюда обращаются каждый раз для получения любого параметра
            // по этому имеет смысл держать готовый объект
            esphome::climate::ClimateTraits traits() override;

            // запрос маленького пакета статуса кондиционера
            bool getStatusSmall();

            // запрос большого пакета статуса кондиционера
            bool getStatusBig();

            // запрос большого и малого пакетов статуса последовательно
            bool getStatusBigAndSmall();

            /** стартовая последовательность пакетов
             *
             * нужна, чтобы не ждать долго обновления статуса кондиционера
             * запускаем сразу, как только удалось подключиться к кондиционеру и прошел первый пинг-пакет
             * возвращаемое значение будет присвоено флагу выполнения последовательности
             * то есть при возврате false последовательность считается не запущенной и будет вызоваться до тех пор, пока не вернет true
             **/
            bool startupSequence();

            /** загружает на выполнение команду
             *
             * стандартная последовательность - это запрос маленького статусного пакета, выполнение команды и повторный запрос
             * такого же статуса для проверки, что всё включилось, ну и для обновления интерфейсов всяких связанных компонентов
             **/
            bool commandSequence(const ac_command_t *cmd);

            // загружает на выполнение последовательность команд на включение/выключение
            bool powerSequence(ac_power pwr = AC_POWER_ON);

            // выключает экран
            bool displayOffSequence();

            // включает экран
            bool displayOnSequence();

            // управляет независимыми функциями (ионизатор, антиплесень, самоочистка)
            bool healthSequence(bool enable);
            bool antifungusSequence(bool enable);
            bool cleanSequence(bool enable);

            // отправляет сплиту заданный набор байт
            // Перед отправкой:
            //      устанавливает первый байт в 0xBB
            //      проверяет, чтобы длина тела пакета в заголовке не превышала длину буфера
            //      рассчитывает и записывает в конец пакета CRC
            bool sendTestPacket(const std::vector<uint8_t> &data);

            // устанавливает ограничение мощности сплита на нужный уровень
            bool powerLimitationSetSequence(uint8_t power_limit, bool set_on = false);

            // включает/выключает ограничение мощности сплита
            bool powerLimitationOnOffSequence(bool enable_limit);

            // включает ограничение мощности сплита
            bool powerLimitationOnSequence();

            // включает ограничение мощности сплита на нужный уровень
            bool powerLimitationOnSequence(uint8_t power_limit);

            // выключает ограничение мощности сплита
            bool powerLimitationOffSequence();

            // конвертирует состояние жалюзи из кодов сплита в коды для фронтенда
            ac_vlouver_frontend AUXvlouverToVlouverFrontend(const ac_louver_V vLouver);

            // возвращает текущее положение шторок в кодах для фронтенда
            ac_vlouver_frontend getCurrentVlouverFrontendState();

            // конвертирует состояние жалюзи из кодов для фронтенда в коды сплита
            ac_louver_V vlouverFrontendToAUXvlouver(const ac_vlouver_frontend vLouver);

            // устанавливает жалюзи в нужное положение по коду сплита
            bool setVLouverSequence(const ac_louver_V vLouver);

            // устанавливает жалюзи в нужное положение по коду для фронтенда
            bool setVLouverFrontendSequence(const ac_vlouver_frontend vLouver);

            // установка жалюзи в определенные положения
            bool setVLouverSwingSequence() { return setVLouverSequence(AC_LOUVERV_SWING_UPDOWN); }
            bool setVLouverStopSequence() { return setVLouverSequence(AC_LOUVERV_OFF); }
            bool setVLouverTopSequence() { return setVLouverSequence(AC_LOUVERV_SWING_TOP); }
            bool setVLouverMiddleAboveSequence() { return setVLouverSequence(AC_LOUVERV_SWING_MIDDLE_ABOVE); }
            bool setVLouverMiddleSequence() { return setVLouverSequence(AC_LOUVERV_SWING_MIDDLE); }
            bool setVLouverMiddleBelowSequence() { return setVLouverSequence(AC_LOUVERV_SWING_MIDDLE_BELOW); }
            bool setVLouverBottomSequence() { return setVLouverSequence(AC_LOUVERV_SWING_BOTTOM); }

            void set_period(uint32_t ms) { this->_update_period = ms; }
            uint32_t get_period() { return this->_update_period; }

            void set_show_action(bool show_action) { this->_show_action = show_action; }
            bool get_show_action() { return this->_show_action; }

            void set_display_inverted(bool display_inverted) { this->_display_inverted = display_inverted; }
            bool get_display_inverted() { return this->_display_inverted; }

            void set_packet_timeout(uint32_t ms);
            uint32_t get_packet_timeout() { return this->_packet_timeout; }

            void set_connection_timeout(uint32_t ms) { this->_connection_timeout_ms = ms; }
            uint32_t get_connection_timeout() const { return this->_connection_timeout_ms; }

            void set_packet_logging(bool enabled) { this->_packet_logging = enabled; }
            bool get_packet_logging() const { return this->_packet_logging; }

            void set_optimistic(bool optimistic) { this->_optimistic = optimistic; }
            bool get_optimistic() { return this->_optimistic; }

            void set_supported_modes(ClimateModeMask modes) { this->_supported_modes = modes; }
            void set_supported_swing_modes(ClimateSwingModeMask modes) { this->_supported_swing_modes = modes; }
            void set_supported_presets(ClimatePresetMask presets) { this->_supported_presets = presets; }
            void set_custom_presets(std::initializer_list<const char *> presets) { this->_supported_custom_presets = presets; }
            void set_custom_fan_modes(std::initializer_list<const char *> modes) { this->_supported_custom_fan_modes = modes; }


            void setup() override;

            void loop() override;
        };

#ifdef USE_SWITCH
        enum aux_ac_switch_type_t : uint8_t
        {
            AUX_SWITCH_DISPLAY = 0,
            AUX_SWITCH_POWER_LIMIT,
            AUX_SWITCH_HEALTH,
            AUX_SWITCH_ANTIFUNGUS,
            AUX_SWITCH_CLEAN,
        };

        template <aux_ac_switch_type_t Type>
        class AirConSwitch : public esphome::switch_::Switch
        {
        public:
            explicit AirConSwitch(AirCon *parent) : parent_(parent) {}

        protected:
            void write_state(bool state) override
            {
                bool ok = false;
                if constexpr (Type == AUX_SWITCH_DISPLAY)
                    ok = state ? this->parent_->displayOnSequence() : this->parent_->displayOffSequence();
                else if constexpr (Type == AUX_SWITCH_POWER_LIMIT)
                    ok = state ? this->parent_->powerLimitationOnSequence() : this->parent_->powerLimitationOffSequence();
                else if constexpr (Type == AUX_SWITCH_HEALTH)
                    ok = this->parent_->healthSequence(state);
                else if constexpr (Type == AUX_SWITCH_ANTIFUNGUS)
                    ok = this->parent_->antifungusSequence(state);
                else if constexpr (Type == AUX_SWITCH_CLEAN)
                    ok = this->parent_->cleanSequence(state);

                if (ok && this->parent_->get_optimistic())
                    this->publish_state(state);
            }

            AirCon *parent_;
        };

        using AirConDisplaySwitch = AirConSwitch<AUX_SWITCH_DISPLAY>;
        using AirConPowerLimitSwitch = AirConSwitch<AUX_SWITCH_POWER_LIMIT>;
        using AirConHealthSwitch = AirConSwitch<AUX_SWITCH_HEALTH>;
        using AirConAntifungusSwitch = AirConSwitch<AUX_SWITCH_ANTIFUNGUS>;
        using AirConCleanSwitch = AirConSwitch<AUX_SWITCH_CLEAN>;
#endif

#ifdef USE_SELECT
        class AirConVLouverSelect : public esphome::select::Select
        {
        public:
            explicit AirConVLouverSelect(AirCon *parent) : parent_(parent) {}

        protected:
            void control(size_t index) override
            {
                if (index > AC_VLOUVER_FRONTEND_BOTTOM)
                    return;
                if (this->parent_->setVLouverFrontendSequence(static_cast<ac_vlouver_frontend>(index)) &&
                    this->parent_->get_optimistic())
                {
                    this->publish_state(index);
                }
            }

            AirCon *parent_;
        };
#endif

#ifdef USE_NUMBER
        class AirConPowerLimitNumber : public esphome::number::Number
        {
        public:
            explicit AirConPowerLimitNumber(AirCon *parent) : parent_(parent) {}

        protected:
            void control(float value) override
            {
                uint8_t limit = static_cast<uint8_t>(lroundf(value));
                if (this->parent_->powerLimitationSetSequence(limit, false) &&
                    this->parent_->get_optimistic())
                {
                    this->publish_state(static_cast<float>(limit));
                }
            }

            AirCon *parent_;
        };
#endif

    } // namespace aux_ac
} // namespace esphome
