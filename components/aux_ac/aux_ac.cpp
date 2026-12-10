#include "aux_ac.h"

namespace esphome
{
    namespace aux_ac
    {

        static const char *const TAG = "AirCon";

        float AirCon::_temp_target_normalise(float temp)
        {
            auto traits = this->get_traits();
            float temp_min = traits.get_visual_min_temperature();
            float temp_max = traits.get_visual_max_temperature();
            if (temp < temp_min)
                temp = temp_min;
            if (temp > temp_max)
                temp = temp_max;
            if (temp < Constants::AC_MIN_TEMPERATURE)
                temp = Constants::AC_MIN_TEMPERATURE;
            if (temp > Constants::AC_MAX_TEMPERATURE)
                temp = Constants::AC_MAX_TEMPERATURE;
            return temp;
        }

        uint8_t AirCon::_power_limitation_value_normalise(uint8_t power_limitation_value)
        {
            if (power_limitation_value < Constants::AC_MIN_INVERTER_POWER_LIMIT)
                power_limitation_value = Constants::AC_MIN_INVERTER_POWER_LIMIT;
            if (power_limitation_value > Constants::AC_MAX_INVERTER_POWER_LIMIT)
                power_limitation_value = Constants::AC_MAX_INVERTER_POWER_LIMIT;
            return power_limitation_value;
        }

        uint8_t AirCon::_allocSequenceGroup()
        {
            _next_group_id++;
            if (_next_group_id == 0)
                _next_group_id = 1;
            return _next_group_id;
        }

        void AirCon::_clearSequenceItem(sequence_item_t &item)
        {
            item.item_type = AC_SIT_NONE;
            item.func = nullptr;
            item.timeout = 0;
            item.msec = 0;
            item.started = false;
            item.group_id = 0;
            item.retries_left = 0;
            _clearCommand(&item.cmd);
        }

        void AirCon::_clearSequence()
        {
            for (uint8_t i = 0; i < AC_SEQUENCE_MAX_LEN; i++)
            {
                _clearSequenceItem(_sequence[i]);
            }
            _sequence_head = 0;
            _sequence_count = 0;
            _clearPacket(&_last_sent_cmd_packet);
            _clearCommand(&_in_flight_cmd);
            _in_flight_cmd_group_id = 0;
            _in_flight_cmd_retries_left = 0;
        }

        void AirCon::_advanceSequenceStep()
        {
            if (_sequence_count == 0)
                return;
            _clearSequenceItem(_sequence[_sequence_head]);
            _sequence_head = (_sequence_head + 1) % AC_SEQUENCE_MAX_LEN;
            _sequence_count--;
        }

        void AirCon::_dropCurrentSequenceGroup()
        {
            if (_sequence_count == 0)
                return;

            uint8_t failed_group = _sequence[_sequence_head].group_id;
            bool should_retry = false;
            ac_command_t retry_cmd;
            uint8_t retry_left = 0;

            if (failed_group != 0)
            {
                // Проверяем, была ли активная неотправленная или неподтверждённая команда SET_PARAMS в этой группе
                if (_in_flight_cmd_group_id == failed_group && _in_flight_cmd_retries_left > 0)
                {
                    should_retry = true;
                    retry_cmd = _in_flight_cmd;
                    retry_left = _in_flight_cmd_retries_left - 1;
                }
                else
                {
                    for (uint8_t offset = 0; offset < _sequence_count; offset++)
                    {
                        uint8_t idx = (_sequence_head + offset) % AC_SEQUENCE_MAX_LEN;
                        if (_sequence[idx].group_id != failed_group)
                            break;
                        if (_sequence[idx].item_type == AC_SIT_FUNC &&
                            _sequence[idx].func == &AirCon::sq_requestDoCommand &&
                            _sequence[idx].retries_left > 0)
                        {
                            should_retry = true;
                            retry_cmd = _sequence[idx].cmd;
                            retry_left = _sequence[idx].retries_left - 1;
                            break;
                        }
                    }
                }
            }

            if (failed_group == 0)
            {
                _advanceSequenceStep();
            }
            else
            {
                while (_sequence_count > 0 && _sequence[_sequence_head].group_id == failed_group)
                {
                    _advanceSequenceStep();
                }
            }

            if (_in_flight_cmd_group_id == failed_group)
            {
                _in_flight_cmd_group_id = 0;
                _in_flight_cmd_retries_left = 0;
            }
            _clearPacket(&_last_sent_cmd_packet);

            if (should_retry && get_has_connection())
            {
                ESP_LOGW(TAG, "Sequence: retrying failed SET_PARAMS command (retries remaining: %u)", retry_left);
                _enqueueCommandSequence(&retry_cmd, retry_left);
            }
        }

        bool AirCon::_hasFreeSequenceStep() const
        {
            return (_sequence_count < AC_SEQUENCE_MAX_LEN);
        }

        uint8_t AirCon::_getFreeSequenceSpace() const
        {
            return (AC_SEQUENCE_MAX_LEN - _sequence_count);
        }

        bool AirCon::_addSequenceStep(const sequence_item_type_t item_type, bool (AirCon::*func)(), const ac_command_t *cmd, uint16_t timeout, uint8_t group_id, uint8_t retries_left)
        {
            if (!_hasFreeSequenceStep())
                return false; // если места нет, то уходим
            if (item_type == AC_SIT_NONE)
                return false; // глупость какая-то, уходим
            if ((item_type == AC_SIT_FUNC) && (func == nullptr))
                return false; // должна быть передана функция для такого типа шага
            if ((item_type != AC_SIT_DELAY) && (item_type != AC_SIT_FUNC))
            {
                // какой-то неизвестный тип
                ESP_LOGD(TAG, "_addSequenceStep: unknown sequence item type = %u", item_type);
                return false;
            }

            uint8_t step = (_sequence_head + _sequence_count) % AC_SEQUENCE_MAX_LEN;
            _clearSequenceItem(_sequence[step]);

            _sequence[step].item_type = item_type;

            // если задержка нулевая, то присваиваем дефолтную задержку
            if (timeout == 0)
                timeout = AC_SEQUENCE_DEFAULT_TIMEOUT;
            _sequence[step].timeout = timeout;

            _sequence[step].func = func;
            _sequence[step].group_id = (group_id != 0) ? group_id : _allocSequenceGroup();
            _sequence[step].retries_left = retries_left;
            if (cmd != nullptr)
                _sequence[step].cmd = *cmd; // так как в структуре команды только простые типы, то можно вот так присваивать

            _sequence_count++;
            return true;
        }

        bool AirCon::_addSequenceDelayStep(uint16_t timeout, uint8_t group_id)
        {
            return this->_addSequenceStep(AC_SIT_DELAY, nullptr, nullptr, timeout, group_id, 0);
        }

        bool AirCon::_addSequenceFuncStep(bool (AirCon::*func)(), const ac_command_t *cmd, uint16_t timeout, uint8_t group_id, uint8_t retries_left)
        {
            return this->_addSequenceStep(AC_SIT_FUNC, func, cmd, timeout, group_id, retries_left);
        }

        bool AirCon::_enqueueStatusSmall(uint8_t group_id)
        {
            if (!_addSequenceFuncStep(&AirCon::sq_requestSmallStatus, nullptr, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id))
            {
                ESP_LOGW(TAG, "getStatusSmall: getSmallInfo request sequence step fail.");
                return false;
            }
            if (!_addSequenceFuncStep(&AirCon::sq_controlSmallStatus, nullptr, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id))
            {
                ESP_LOGW(TAG, "getStatusSmall: getSmallInfo control sequence step fail.");
                return false;
            }
            return true;
        }

        bool AirCon::_enqueueStatusBig(uint8_t group_id)
        {
            if (!_addSequenceFuncStep(&AirCon::sq_requestBigStatus, nullptr, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id))
            {
                ESP_LOGW(TAG, "getStatusBig: getBigInfo request sequence step fail.");
                return false;
            }
            if (!_addSequenceFuncStep(&AirCon::sq_controlBigStatus, nullptr, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id))
            {
                ESP_LOGW(TAG, "getStatusBig: getBigInfo control sequence step fail.");
                return false;
            }
            return true;
        }

        void AirCon::_doSequence()
        {
            if (!hasSequence())
                return;

            sequence_item_t &curr = _sequence[_sequence_head];

            // смотрим тип текущего элемента в последовательности
            switch (curr.item_type)
            {
            case AC_SIT_FUNC:
            {
                // если указатель на функцию пустой, то отменяем текущую транзакцию
                if (curr.func == nullptr)
                {
                    ESP_LOGW(TAG, "Sequence [step %u]: function pointer is NULL, dropping transaction", _sequence_head);
                    _dropCurrentSequenceGroup();
                    return;
                }

                // сохраняем время начала шага
                if (!curr.started)
                {
                    curr.started = true;
                    curr.msec = millis();
                    ESP_LOGV(TAG, "Sequence [step %u]: step started", _sequence_head);
                }

                // если таймаут не указан, берем значение по-умолчанию
                if (curr.timeout == 0)
                    curr.timeout = AC_SEQUENCE_DEFAULT_TIMEOUT;

                // если время вышло, отменяем только текущую транзакцию (оставляя последующие команды в очереди)
                if (millis() - curr.msec >= curr.timeout)
                {
                    ESP_LOGW(TAG, "Sequence  [step %u]: step timed out (it took %" PRIu32 " ms instead of %u ms)", _sequence_head, millis() - curr.msec, curr.timeout);
                    _dropCurrentSequenceGroup();
                    return;
                }

                // можно вызывать функцию
                // она самостоятельно сдвигает голову очереди _advanceSequenceStep()
                if (!(this->*curr.func)())
                {
                    ESP_LOGW(TAG, "Sequence  [step %u]: error occurred in step function (after %" PRIu32 " ms)", _sequence_head, millis() - curr.msec);
                    _dropCurrentSequenceGroup();
                    return;
                }
                break;
            }

            case AC_SIT_DELAY:
            { // это пауза в последовательности
                // пауза задается параметром timeout элемента последовательности
                // начало паузы сохраняется в параметре msec

                // сохраняем время начала паузы
                if (!curr.started)
                {
                    curr.started = true;
                    curr.msec = millis();
                    ESP_LOGV(TAG, "Sequence [step %u]: begin delay (%u ms)", _sequence_head, curr.timeout);
                }

                // если время вышло, то переходим на следующий шаг
                if (millis() - curr.msec >= curr.timeout)
                {
                    ESP_LOGV(TAG, "Sequence  [step %u]: delay culminated (plan = %u ms, fact = %" PRIu32 " ms)", _sequence_head, curr.timeout, millis() - curr.msec);
                    _advanceSequenceStep();
                }
                break;
            }

            case AC_SIT_NONE: // шаги закончились
            default:          // или какой-то мусор в последовательности
                // надо очистить последовательность и уходить
                ESP_LOGV(TAG, "Sequence [step %u]: sequence complete", _sequence_head);
                _clearSequence();
                break;
            }
        }

        void AirCon::_clearCommand(ac_command_t *cmd)
        {
            cmd->clean = AC_CLEAN_UNTOUCHED;
            cmd->display = AC_DISPLAY_UNTOUCHED;
            cmd->fanMute = AC_FANMUTE_UNTOUCHED;
            cmd->fanSpeed = AC_FANSPEED_UNTOUCHED;
            cmd->fanTurbo = AC_FANTURBO_UNTOUCHED;
            cmd->health = AC_HEALTH_UNTOUCHED;
            cmd->health_status = AC_HEALTH_STATUS_UNTOUCHED;
            cmd->louver.louver_h = AC_LOUVERH_UNTOUCHED;
            cmd->louver.louver_v = AC_LOUVERV_UNTOUCHED;
            cmd->mildew = AC_MILDEW_UNTOUCHED;
            cmd->mode = AC_MODE_UNTOUCHED;
            cmd->t_unit = AC_TEMPERATURE_UNIT_UNTOUCHED;
            cmd->power = AC_POWER_UNTOUCHED;
            cmd->sleep = AC_SLEEP_UNTOUCHED;
            cmd->timer = AC_TIMER_UNTOUCHED;
            cmd->timer_hours = 0;
            cmd->timer_minutes = 0;
            cmd->temp_target = NAN;
            cmd->temp_target_matter = false;
            cmd->temp_ambient = NAN;
            cmd->temp_outdoor = 0;
            cmd->temp_inbound = 0;
            cmd->temp_outbound = 0;
            cmd->temp_compressor = 0;
            cmd->realFanSpeed = AC_REAL_FAN_UNTOUCHED;
            cmd->inverter_power = 0;
            cmd->defrost = false;
            cmd->power_lim_state = AC_POWLIMSTAT_UNTOUCHED;
            cmd->power_lim_value = AC_POWLIMVAL_UNTOUCHED;
        }

        void AirCon::_mergeCommand(ac_command_t &dst, const ac_command_t &src)
        {
            if (src.temp_target_matter)
            {
                dst.temp_target = src.temp_target;
                dst.temp_target_matter = true;
            }
            if (src.power != AC_POWER_UNTOUCHED)
                dst.power = src.power;
            if (src.clean != AC_CLEAN_UNTOUCHED)
                dst.clean = src.clean;
            if (src.health != AC_HEALTH_UNTOUCHED)
                dst.health = src.health;
            if (src.health_status != AC_HEALTH_STATUS_UNTOUCHED)
                dst.health_status = src.health_status;
            if (src.mode != AC_MODE_UNTOUCHED)
                dst.mode = src.mode;
            if (src.t_unit != AC_TEMPERATURE_UNIT_UNTOUCHED)
                dst.t_unit = src.t_unit;
            if (src.sleep != AC_SLEEP_UNTOUCHED)
                dst.sleep = src.sleep;
            if (src.louver.louver_h != AC_LOUVERH_UNTOUCHED)
                dst.louver.louver_h = src.louver.louver_h;
            if (src.louver.louver_v != AC_LOUVERV_UNTOUCHED)
                dst.louver.louver_v = src.louver.louver_v;
            if (src.fanSpeed != AC_FANSPEED_UNTOUCHED)
                dst.fanSpeed = src.fanSpeed;
            if (src.fanTurbo != AC_FANTURBO_UNTOUCHED)
                dst.fanTurbo = src.fanTurbo;
            if (src.fanMute != AC_FANMUTE_UNTOUCHED)
                dst.fanMute = src.fanMute;
            if (src.display != AC_DISPLAY_UNTOUCHED)
                dst.display = src.display;
            if (src.mildew != AC_MILDEW_UNTOUCHED)
                dst.mildew = src.mildew;
            if (src.timer != AC_TIMER_UNTOUCHED)
            {
                dst.timer = src.timer;
                dst.timer_hours = src.timer_hours;
                dst.timer_minutes = src.timer_minutes;
            }
            if (src.power_lim_state != AC_POWLIMSTAT_UNTOUCHED)
                dst.power_lim_state = src.power_lim_state;
            if (src.power_lim_value != AC_POWLIMVAL_UNTOUCHED)
                dst.power_lim_value = src.power_lim_value;
        }

        void AirCon::_clearBuffer(uint8_t *buf)
        {
            memset(buf, 0, AC_BUFFER_SIZE);
        }

        void AirCon::_clearPacket(packet_t *pckt)
        {
            if (pckt == nullptr)
            {
                ESP_LOGE(TAG, "Clear packet error: pointer is NULL!");
                return;
            }
            pckt->crc = nullptr;
            pckt->header = (packet_header_t *)(pckt->data); // заголовок же всегда стартует с начала пакета
            pckt->msec = 0;
            pckt->bytesLoaded = 0;
            pckt->body = nullptr;
            _clearBuffer(pckt->data);
        }

        void AirCon::_clearInPacket()
        {
            _clearPacket(&_inPacket);
        }

        void AirCon::_clearPingReplyPacket()
        {
            _clearPacket(&_pingReplyPacket);
            _pingReplyPacket.header->start_byte = AC_PACKET_START_BYTE;
            _pingReplyPacket.header->wifi = AC_PACKET_ANSWER;
        }

        void AirCon::_clearOutPacket()
        {
            _clearPacket(&_outPacket);
            _outPacket.header->start_byte = AC_PACKET_START_BYTE; // для исходящего сразу ставим стартовый байт
            _outPacket.header->wifi = AC_PACKET_ANSWER;           // для исходящего пакета сразу ставим признак ответа
        }

        bool AirCon::_copyPacket(packet_t *dest, packet_t *src)
        {
            if (dest == nullptr)
                return false;
            if (src == nullptr)
                return false;

            dest->msec = src->msec;
            dest->bytesLoaded = src->bytesLoaded;
            memcpy(dest->data, src->data, AC_BUFFER_SIZE);
            dest->header = (packet_header_t *)dest->data;
            dest->body = nullptr;
            dest->crc = nullptr;
            if (dest->header->body_length <= AC_MAX_BODY_SIZE)
            {
                if (dest->header->body_length > 0)
                    dest->body = &dest->data[AC_HEADER_SIZE];
                dest->crc = (packet_crc_t *)&dest->data[AC_HEADER_SIZE + dest->header->body_length];
            }

            return true;
        }

        void AirCon::_setStateMachineState(acsm_state state)
        {
            if (_ac_state == state)
                return; // состояние не меняется

            _ac_state = state;

            switch (state)
            {
            case ACSM_IDLE:
                ESP_LOGV(TAG, "State changed to ACSM_IDLE.");
                break;

            case ACSM_RECEIVING_PACKET:
                ESP_LOGV(TAG, "State changed to ACSM_RECEIVING_PACKET.");
                break;

            case ACSM_PARSING_PACKET:
                ESP_LOGV(TAG, "State changed to ACSM_PARSING_PACKET.");
                break;

            case ACSM_SENDING_PACKET:
                ESP_LOGV(TAG, "State changed to ACSM_SENDING_PACKET.");
                break;

            default:
                ESP_LOGV(TAG, "State changed to ACSM_IDLE by default. Given state is %02X.", state);
                _ac_state = ACSM_IDLE;
                break;
            }
        }

        void AirCon::_doIdleState()
        {
            // Если нет входящих данных, выполняем очередной шаг последовательности и отправляем исходящий пакет
            if (this->available() == 0)
            {
                _doSequence();

                if (_pingReplyPacket.bytesLoaded > 0 || _outPacket.bytesLoaded > 0)
                    _setStateMachineState(ACSM_SENDING_PACKET);
                // больше дел нет - выходим
                return;
            };

            if (this->peek() == AC_PACKET_START_BYTE)
            {
                // если во входящий пакет что-то уже загружено, значит это какие-то ошибочные данные или неизвестные пакеты
                // надо эту инфу вывалить в лог
                if (_inPacket.bytesLoaded > 0)
                {
                    ESP_LOGD(TAG, "Start byte received but there are some unparsed bytes in the buffer:");
                    _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_DEBUG, __LINE__);
                }
                _clearInPacket();
                _inPacket.msec = millis();
                _setStateMachineState(ACSM_RECEIVING_PACKET);
            }
            else
            {
                while (this->available() > 0)
                {
                    // если наткнулись на старт пакета, то выходим из while
                    // если какие-то данные были загружены в буфер, то они будут выгружены в лог при загрузке нового пакета
                    if (this->peek() == AC_PACKET_START_BYTE)
                        break;

                    // читаем байт в буфер входящего пакета
                    _inPacket.data[_inPacket.bytesLoaded] = this->read();
                    _inPacket.bytesLoaded++;

                    // если буфер уже полон, надо его вывалить в лог и очистить
                    if (_inPacket.bytesLoaded >= AC_BUFFER_SIZE)
                    {
                        ESP_LOGD(TAG, "Some unparsed data on the bus:");
                        _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_DEBUG, __LINE__);
                        _clearInPacket();
                    }
                }
            }
        }

        void AirCon::_doReceivingPacketState()
        {
            while (this->available() > 0)
            {
                // если в буфере пакета данных уже под завязку, то надо сообщить о проблеме и выйти
                if (_inPacket.bytesLoaded >= AC_BUFFER_SIZE)
                {
                    ESP_LOGW(TAG, "Receiver: packet buffer overflow!");
                    _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                    _clearInPacket();
                    _setStateMachineState(ACSM_IDLE);
                    return;
                }

                _inPacket.data[_inPacket.bytesLoaded] = this->read();
                _inPacket.bytesLoaded++;

                // данных достаточно для заголовка
                if (_inPacket.bytesLoaded == AC_HEADER_SIZE)
                {
                    // проверяем, что заявленная длина тела помещается в буфер
                    if (_inPacket.header->body_length > AC_MAX_BODY_SIZE)
                    {
                        ESP_LOGW(TAG, "Receiver: invalid body_length (%u > %u), dropping packet!", _inPacket.header->body_length, AC_MAX_BODY_SIZE);
                        _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                        _clearInPacket();
                        _setStateMachineState(ACSM_IDLE);
                        return;
                    }

                    // уже знаем размер пакета и можем установить указатели на тело пакета и CRC
                    _inPacket.crc = (packet_crc_t *)&(_inPacket.data[AC_HEADER_SIZE + _inPacket.header->body_length]);
                    if (_inPacket.header->body_length > 0)
                        _inPacket.body = &(_inPacket.data[AC_HEADER_SIZE]);

                    ESP_LOGV(TAG, "Header loaded: timestamp = %010" PRIu32 ", start byte = %02X, packet type = %02X, body size = %02X", _inPacket.msec, _inPacket.header->start_byte, _inPacket.header->packet_type, _inPacket.header->body_length);
                }

                // если все байты пакета загружены, надо его распарсить
                // максимальный по размеру пакет будет упираться в размер буфера. если такой пакет здесь не уйдет на парсинг,
                // то на следующей итерации будет ошибка о переполнении буфера, которая в начале цикла while
                if (_inPacket.bytesLoaded >= AC_HEADER_SIZE &&
                    _inPacket.bytesLoaded == AC_HEADER_SIZE + _inPacket.header->body_length + AC_CRC_SIZE)
                {
                    ESP_LOGV(TAG, "Packet loaded: timestamp = %010" PRIu32 ", start byte = %02X, packet type = %02X, body size = %02X, crc = [%02X, %02X].", _inPacket.msec, _inPacket.header->start_byte, _inPacket.header->packet_type, _inPacket.header->body_length, _inPacket.crc->crc[0], _inPacket.crc->crc[1]);
                    ESP_LOGV(TAG, "Loaded %02u bytes for a %" PRIu32 " ms.", _inPacket.bytesLoaded, (millis() - _inPacket.msec));
                    _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_VERBOSE, __LINE__);
                    _setStateMachineState(ACSM_PARSING_PACKET);
                    return;
                }
            }

            // если пакет не загружен, а время вышло, то надо вернуться в IDLE
            if (millis() - _inPacket.msec >= this->_packet_timeout)
            {
                ESP_LOGW(TAG, "Receiver: packet timed out!");
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                _clearInPacket();
                _setStateMachineState(ACSM_IDLE);
                return;
            }
        }

        void AirCon::_doParsingPacket()
        {
            if (!_checkCRC(&_inPacket))
            {
                ESP_LOGE(TAG, "Parser: packet CRC fail!");
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_ERROR, __LINE__);
                _clearInPacket();
                _setStateMachineState(ACSM_IDLE);
                return;
            }

            bool stateChangedFlag = false; // флаг, показывающий, изменилось ли состояние кондиционера
            uint8_t stateByte = 0;         // переменная для временного сохранения текущих параметров сплита для проверки их изменения
            float stateFloat = 0.0;        // переменная для временного сохранения текущих параметров сплита для проверки их изменения

            // вначале выводим полученный пакет в лог, если включено логирование пакетов
            if (_packet_logging)
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_DEBUG, __LINE__);

            // разбираем тип пакета
            switch (_inPacket.header->packet_type)
            {
            case AC_PTYPE_PING:
            { // ping-пакет, рассылается кондиционером каждые 3 сек.; модуль на него отвечает

                if (_inPacket.header->body_length != 0)
                { // у входящего ping-пакета тело должно отсутствовать
                    // если тело есть, то жалуемся в лог
                    ESP_LOGW(TAG, "Parser: ping packet should not to have body. Received one has body length %02X.", _inPacket.header->body_length);
                    // очищаем пакет
                    _clearInPacket();
                    _setStateMachineState(ACSM_IDLE);
                    break;
                }

                ESP_LOGV(TAG, "Parser: ping packet received");
                // поднимаем флаг, что есть коннект с кондиционером
                _has_connection = true;
                _last_ping_ms = millis();
                _publish_binary_if_changed(sensor_connection_state_, true);

                // надо отправлять ответ на пинг в отдельный буфер, чтобы не затереть _outPacket
                _clearPingReplyPacket();
                _pingReplyPacket.msec = millis();
                _pingReplyPacket.header->packet_type = AC_PTYPE_PING;
                _pingReplyPacket.header->ping_answer_01 = 0x01; // магия, детали тут: https://github.com/GrKoR/AUX_HVAC_Protocol#packet_type_ping
                _pingReplyPacket.header->body_length = 8;
                _pingReplyPacket.body = &(_pingReplyPacket.data[AC_HEADER_SIZE]);

                // заполняем тело пакета
                packet_ping_answer_body_t *ping_body;
                ping_body = (packet_ping_answer_body_t *)(_pingReplyPacket.body);
                ping_body->byte_1C = 0x1C;
                ping_body->byte_27 = 0x27;

                // расчет контрольной суммы и прописывание её в пакет
                _pingReplyPacket.crc = (packet_crc_t *)&(_pingReplyPacket.data[AC_HEADER_SIZE + _pingReplyPacket.header->body_length]);
                _setCRC16(&_pingReplyPacket);
                _pingReplyPacket.bytesLoaded = AC_HEADER_SIZE + _pingReplyPacket.header->body_length + 2;

                ESP_LOGV(TAG, "Parser: generated ping answer. Waiting for sending.");

                // до отправки пинг-ответа проверяем, не выполнялась ли стартовая последовательность команд
                // по задумке она выполняется после подключения к кондиционеру после ответа на первый пинг
                // нужна для максимально быстрого определния текущих параметров кондиционера
                if (!_startupSequenceComplete)
                {
                    _startupSequenceComplete = startupSequence();
                }

                _setStateMachineState(ACSM_SENDING_PACKET);

                break;
            }

            case AC_PTYPE_CMD:
            { // команда сплиту; модуль отправляет такие команды, когда что-то хочет от сплита
                //  сплит такие команды отправлять не должен, поэтому жалуемся в лог
                ESP_LOGW(TAG, "Parser: packet type=0x06 received from HVAC. This isn't expected.");
                // очищаем пакет
                _clearInPacket();
                _setStateMachineState(ACSM_IDLE);
                break;
            }

            case AC_PTYPE_INFO:
            { // информационный пакет
                ESP_LOGV(TAG, "Parser: status packet received");
                // смотрим тип поступившего пакета по второму байту тела
                // но вначале проверяем, что такое тело вообще есть
                if ((_inPacket.body == nullptr) || (_inPacket.bytesLoaded < AC_HEADER_SIZE + 4) || (_inPacket.header->body_length < 2))
                {
                    ESP_LOGW(TAG, "Parser: packet type=0x07 without body. Error!");
                    _clearInPacket();
                    _setStateMachineState(ACSM_IDLE);
                    break;
                }
                // теперь можно проверять второй байт тела пакета
                switch (_inPacket.body[1])
                {
                case AC_CMD_STATUS_SMALL:
                { // маленький пакет статуса кондиционера
                    ESP_LOGV(TAG, "Parser: status packet type = small");
                    if (_inPacket.header->body_length < sizeof(packet_small_info_body_t))
                    {
                        ESP_LOGW(TAG, "Parser: small status body too short (%u < %u)", _inPacket.header->body_length, (unsigned int)sizeof(packet_small_info_body_t));
                        break;
                    }
                    stateChangedFlag = false;

                    // будем обращаться к телу пакета через указатель на структуру
                    packet_small_info_body_t *small_info_body;
                    small_info_body = (packet_small_info_body_t *)(_inPacket.body);

                    // в малом пакете передается большое количество установленных пользователем параметров работы
                    // stateFloat = 8.0 + (float)(small_info_body->target_temp_int) + ((small_info_body->target_temp_frac_bool) ? 0.5 : 0.0);
                    stateFloat = 8.0 + (float)(small_info_body->target_temp_int) + (small_info_body->target_temp_frac_dec / 10.0);
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_target != stateFloat);
                    _current_ac_state.temp_target = stateFloat;
                    _current_ac_state.temp_target_matter = true;

                    stateByte = small_info_body->v_louver;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.louver.louver_v != (ac_louver_V)stateByte);
                    _current_ac_state.louver.louver_v = (ac_louver_V)stateByte;

                    stateByte = small_info_body->h_louver & AC_LOUVERH_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.louver.louver_h != (ac_louver_H)stateByte);
                    _current_ac_state.louver.louver_h = (ac_louver_H)stateByte;

                    stateByte = small_info_body->fan_speed & AC_FANSPEED_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.fanSpeed != (ac_fanspeed)stateByte);
                    _current_ac_state.fanSpeed = (ac_fanspeed)stateByte;

                    stateByte = small_info_body->fan_turbo_and_mute & AC_FANTURBO_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.fanTurbo != (ac_fanturbo)stateByte);
                    _current_ac_state.fanTurbo = (ac_fanturbo)stateByte;

                    stateByte = small_info_body->fan_turbo_and_mute & AC_FANMUTE_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.fanMute != (ac_fanmute)stateByte);
                    _current_ac_state.fanMute = (ac_fanmute)stateByte;

                    stateByte = small_info_body->mode & AC_MODE_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.mode != (ac_mode)stateByte);
                    _current_ac_state.mode = (ac_mode)stateByte;

                    stateByte = small_info_body->mode & AC_TEMPERATURE_UNIT_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.t_unit != (ac_temperature_unit)stateByte);
                    _current_ac_state.t_unit = (ac_temperature_unit)stateByte;

                    stateByte = small_info_body->mode & AC_SLEEP_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.sleep != (ac_sleep)stateByte);
                    _current_ac_state.sleep = (ac_sleep)stateByte;

                    stateByte = small_info_body->status & AC_POWER_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.power != (ac_power)stateByte);
                    _current_ac_state.power = (ac_power)stateByte;

                    stateByte = small_info_body->status & AC_HEALTH_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.health != (ac_health)stateByte);
                    _current_ac_state.health = (ac_health)stateByte;

                    stateByte = small_info_body->status & AC_HEALTH_STATUS_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.health_status != (ac_health_status)stateByte);
                    _current_ac_state.health_status = (ac_health_status)stateByte;

                    stateByte = small_info_body->status & AC_CLEAN_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.clean != (ac_clean)stateByte);
                    _current_ac_state.clean = (ac_clean)stateByte;

                    stateByte = small_info_body->display_and_mildew & AC_DISPLAY_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.display != (ac_display)stateByte);
                    _current_ac_state.display = (ac_display)stateByte;

                    stateByte = small_info_body->display_and_mildew & AC_MILDEW_MASK;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.mildew != (ac_mildew)stateByte);
                    _current_ac_state.mildew = (ac_mildew)stateByte;

                    stateByte = AC_POWLIMSTAT_ON * small_info_body->inverter_power_limitation_enable;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.power_lim_state != (ac_powLim_state)stateByte);
                    _current_ac_state.power_lim_state = (ac_powLim_state)stateByte;

                    stateByte = small_info_body->inverter_power_limitation_value;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.power_lim_value != stateByte);
                    _current_ac_state.power_lim_value = stateByte;

                    if (!_has_small_status)
                    {
                        _has_small_status = true;
                        stateChangedFlag = true;
                    }

                    // уведомляем об изменении статуса сплита
                    if (stateChangedFlag)
                        stateChanged();

                    break;
                }

                case AC_CMD_STATUS_BIG: // большой пакет статуса кондиционера
                case 0x20:
                case 0x22:
                case 0x23:
                case 0x24:
                case 0x25:
                case 0x26:
                case 0x27:
                case 0x28:
                case 0x29:
                case 0x2A:
                case 0x2B:
                case AC_CMD_STATUS_PERIODIC: // 0x2C
                case 0x2D:
                case 0x2E:
                case 0x2F:
                { // периодические пакеты статуса (0x20..0x2F), структура аналогична большому пакету статуса
                    ESP_LOGV(TAG, "Parser: status packet type = big or periodic (0x%02X)", _inPacket.body[1]);
                    if (_inPacket.header->body_length < sizeof(packet_big_info_body_t))
                    {
                        ESP_LOGW(TAG, "Parser: big status body too short (%u < %u)", _inPacket.header->body_length, (unsigned int)sizeof(packet_big_info_body_t));
                        break;
                    }
                    stateChangedFlag = false;

                    // будем обращаться к телу пакета через указатель на структуру
                    packet_big_info_body_t *big_info_body;
                    big_info_body = (packet_big_info_body_t *)(_inPacket.body);

                    // тип кондея (инвертор или старт стоп)
                    _is_inverter = big_info_body->is_inverter;

                    // температура воздуха в помещении по версии сплит-системы
                    stateFloat = static_cast<int16_t>(big_info_body->ambient_temperature_int) - 0x20 + static_cast<float>(big_info_body->ambient_temperature_frac & 0x0f) / 10.0f;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_ambient != stateFloat);
                    _current_ac_state.temp_ambient = stateFloat;

                    // некая температура из наружного блока, скорее всего температура испарителя
                    // GK: фильтрацию тут убрал. Лучше это делать в ESPHome. Для этого у сенсора есть возможности. А тут лучше иметь чистые значения для аналлиза.
                    int16_t stateInt16 = static_cast<int16_t>(big_info_body->outdoor_temperature) - 0x20;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_outdoor != stateInt16);
                    _current_ac_state.temp_outdoor = stateInt16;

                    // температура входящей магистрали
                    stateInt16 = static_cast<int16_t>(big_info_body->in_temperature_int) - 0x20;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_inbound != stateInt16);
                    _current_ac_state.temp_inbound = stateInt16;

                    // температура исходящей магистрали
                    stateInt16 = static_cast<int16_t>(big_info_body->out_temperature_int) - 0x20;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_outbound != stateInt16);
                    _current_ac_state.temp_outbound = stateInt16;

                    // температура компрессора внешнего блока
                    stateInt16 = static_cast<int16_t>(big_info_body->compressor_temperature_int) - 0x20;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.temp_compressor != stateInt16);
                    _current_ac_state.temp_compressor = stateInt16;

                    // реальная скорость пропеллера
                    stateByte = big_info_body->realFanSpeed;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.realFanSpeed != (ac_realFan)stateByte);
                    _current_ac_state.realFanSpeed = (ac_realFan)stateByte;

                    // мощность инвертора
                    stateByte = big_info_body->inverter_power;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.inverter_power != stateByte);
                    _current_ac_state.inverter_power = stateByte;

                    // режим разморозки
                    // bool temp = (big_info_body->needDefrost && big_info_body->defrostMode);
                    // TODO: need additional info for bit big_info_body->needDefrost
                    // Some HVACs use it but others don't (they use bit 3 instead of bit 4 (needDefrost))
                    bool temp = big_info_body->defrostMode;
                    stateChangedFlag = stateChangedFlag || (_current_ac_state.defrost != temp);
                    _current_ac_state.defrost = temp;

                    if (!_has_big_status)
                    {
                        _has_big_status = true;
                        stateChangedFlag = true;
                    }

                    // уведомляем об изменении статуса сплита
                    if (stateChangedFlag)
                        stateChanged();

                    break;
                }

                case AC_CMD_SET_PARAMS:
                { // такой статусный пакет присылается кондиционером в ответ на команду установки параметров
                    // в теле пакета нет ничего примечательного
                    // в байтах 2 и 3 тела передается CRC пакета поступившей команды, на которую сплит отвечает
                    // я решил этот момент тут не проверять и не контролировать.
                    // корректную установку параметров можно определить, запросив статус кондиционера сразу после получения этой команды кондея
                    // в настоящий момент проверка сделана в механизме sequences
                    break;
                }

                default:
                    ESP_LOGW(TAG, "Parser: status packet type = unknown (%02X)", _inPacket.body[1]);
                    break;
                }
                _setStateMachineState(ACSM_IDLE);
                break;
            }

            case AC_PTYPE_INIT: // инициирующий пакет; присылается сплитом, если кнопка HEALTH на пульте нажимается 8 раз; как там и что работает - не разбирался.
            case AC_PTYPE_UNKN: // какой-то странный пакет, отправляемый пультом при инициации и иногда при включении питания... как работает и зачем нужен - не разбирался, сплит на него вроде бы не реагирует
            default:
                // игнорируем. Для нашего случая эти пакеты не важны
                _setStateMachineState(ACSM_IDLE);
                break;
            }

            // если есть последовательность команд, то надо отработать проверку последовательности
            if (hasSequence())
                _doSequence();

            // после разбора входящего пакета его надо очистить
            _clearInPacket();
        }

        void AirCon::_doSendingPacketState()
        {
            // приоритетно отправляем ответ на пинг, не затирая отложенный командный пакет
            packet_t *pktToSend = nullptr;
            bool isPingReply = false;
            if (_pingReplyPacket.bytesLoaded > 0 && _pingReplyPacket.crc != nullptr)
            {
                pktToSend = &_pingReplyPacket;
                isPingReply = true;
            }
            else if (_outPacket.bytesLoaded > 0 && _outPacket.crc != nullptr)
            {
                pktToSend = &_outPacket;
            }

            // если нет исходящего пакета, то выходим
            if (pktToSend == nullptr)
            {
                ESP_LOGV(TAG, "Sender: no packet to send.");
                _setStateMachineState(ACSM_IDLE);
                return;
            }

            ESP_LOGV(TAG, "Sender: sending packet.");

            this->write_array(pktToSend->data, pktToSend->bytesLoaded);

            if (_packet_logging)
                _debugPrintPacket(pktToSend, ESPHOME_LOG_LEVEL_DEBUG, __LINE__);
            ESP_LOGV(TAG, "Sender: %u bytes sent (%" PRIu32 " ms).", pktToSend->bytesLoaded, millis() - pktToSend->msec);
            if (isPingReply)
                _clearPingReplyPacket();
            else
                _clearOutPacket();

            _setStateMachineState(ACSM_IDLE);
        }

        void AirCon::_debugPrintPacket(const packet_t *packet, uint8_t dbgLevel, unsigned int line)
        {
            if (packet == nullptr || dbgLevel > ESPHOME_LOG_LEVEL)
                return;

            // определяем, полноценный ли пакет нам передан
            bool notAPacket = (packet->crc == nullptr) || (packet->data[0] != AC_PACKET_START_BYTE);

            // если пакет по длине меньше, чем указано в фильтре, то не выводим.
            // если вывод пакетов отключен с помощью директивы HOLMES_WORKS, то тоже не выводим.
            // "не пакеты" выводим всегда, так как от них зависит отладка багов
#if HOLMES_FILTER_LEN > 0
            if ((!notAPacket) && (packet->header->body_length < HOLMES_FILTER_LEN))
                return;
#endif
            if ((!notAPacket) && (!HOLMES_WORKS))
                return;

            const char *dir = "[--] ";
            if (packet == &_inPacket)
                dir = "[<=] ";
            else if (packet == &_outPacket || packet == &_pingReplyPacket)
                dir = "[=>] ";

            char buf[224];
            size_t pos = 0;
            int written = snprintf(buf, sizeof(buf), "%010" PRIu32 ": %s", packet->msec, dir);
            if (written > 0)
                pos = static_cast<size_t>(written) < sizeof(buf) ? static_cast<size_t>(written) : sizeof(buf) - 1;

            uint8_t count = packet->bytesLoaded <= AC_BUFFER_SIZE ? packet->bytesLoaded : AC_BUFFER_SIZE;
            for (uint8_t i = 0; i < count && pos + 1 < sizeof(buf); i++)
            {
                if ((!notAPacket) && (i == 0))
                {
                    written = snprintf(buf + pos, sizeof(buf) - pos, "%s", HOLMES_HEADER_BRACKET_OPEN);
                    if (written > 0)
                        pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;
                }
                if ((!notAPacket) && (i == packet->header->body_length + AC_HEADER_SIZE))
                {
                    written = snprintf(buf + pos, sizeof(buf) - pos, "%s", HOLMES_CRC_BRACKET_OPEN);
                    if (written > 0)
                        pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;
                }

                written = snprintf(buf + pos, sizeof(buf) - pos, HOLMES_BYTE_FORMAT, packet->data[i]);
                if (written > 0)
                    pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;

                if ((!notAPacket) && (i == AC_HEADER_SIZE - 1))
                {
                    written = snprintf(buf + pos, sizeof(buf) - pos, "%s", HOLMES_HEADER_BRACKET_CLOSE);
                    if (written > 0)
                        pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;
                }
                if ((!notAPacket) && (i == packet->header->body_length + AC_HEADER_SIZE + AC_CRC_SIZE - 1))
                {
                    written = snprintf(buf + pos, sizeof(buf) - pos, "%s", HOLMES_CRC_BRACKET_CLOSE);
                    if (written > 0)
                        pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;
                }

                written = snprintf(buf + pos, sizeof(buf) - pos, "%s", HOLMES_DELIMITER);
                if (written > 0)
                    pos += static_cast<size_t>(written) < sizeof(buf) - pos ? static_cast<size_t>(written) : sizeof(buf) - pos - 1;
            }

            esp_log_printf_(dbgLevel, TAG, line, "%s", buf);
        }

        uint16_t AirCon::_CRC16(const uint8_t *data, uint8_t len)
        {
            uint32_t crc = 0;

            // рассчитываем CRC16 напрямую без промежуточного копирования в стек
            uint8_t i = 0;
            for (; i + 1 < len; i += 2)
            {
                uint32_t word = (static_cast<uint32_t>(data[i]) << 8) | data[i + 1];
                crc += word;
            }
            // если длина данных нечетная, дополняем последний байт нулевым младшим байтом
            if (i < len)
            {
                crc += static_cast<uint32_t>(data[i]) << 8;
            }

            while (crc >> 16)
            {
                crc = (crc >> 16) + (crc & 0xFFFF);
            }
            crc = ~crc;

            return static_cast<uint16_t>(crc & 0xFFFF);
        }

        void AirCon::_setCRC16(packet_t *pack)
        {
            // если пакет не указан, то устанавливаем CRC для исходящего пакета
            if (pack == nullptr)
                pack = &_outPacket;

            if (pack->header->body_length > AC_MAX_BODY_SIZE)
            {
                ESP_LOGE(TAG, "CRC set: invalid body_length (%u > %u).", pack->header->body_length, AC_MAX_BODY_SIZE);
                return;
            }

            uint16_t crc16 = _CRC16(pack->data, AC_HEADER_SIZE + pack->header->body_length);

            // если забыли указатель на crc установить, то устанавливаем
            if (pack->crc == nullptr)
                pack->crc = (packet_crc_t *)&(pack->data[AC_HEADER_SIZE + pack->header->body_length]);

            pack->crc->crc[0] = static_cast<uint8_t>((crc16 >> 8) & 0xFF);
            pack->crc->crc[1] = static_cast<uint8_t>(crc16 & 0xFF);
            return;
        }

        bool AirCon::_checkCRC(packet_t *pack)
        {
            // если пакет не указан, то проверяем входящий
            if (pack == nullptr)
                pack = &_inPacket;
            if (pack->bytesLoaded < AC_HEADER_SIZE + AC_CRC_SIZE ||
                pack->header->body_length > AC_MAX_BODY_SIZE ||
                pack->bytesLoaded != AC_HEADER_SIZE + pack->header->body_length + AC_CRC_SIZE)
            {
                ESP_LOGW(TAG, "CRC check: incoming packet size error.");
                return false;
            }
            // если забыли указатель на crc установить, то устанавливаем
            if (pack->crc == nullptr)
                pack->crc = (packet_crc_t *)&(pack->data[AC_HEADER_SIZE + pack->header->body_length]);

            uint16_t crc16 = _CRC16(pack->data, AC_HEADER_SIZE + pack->header->body_length);

            return ((pack->crc->crc[0] == static_cast<uint8_t>((crc16 >> 8) & 0xFF)) &&
                    (pack->crc->crc[1] == static_cast<uint8_t>(crc16 & 0xFF)));
        }

        void AirCon::_fillStatusSmall(packet_t *pack)
        {
            // по умолчанию заполняем исходящий пакет
            if (pack == nullptr)
                pack = &_outPacket;

            // присваиваем параметры пакета
            pack->msec = millis();
            pack->header->start_byte = AC_PACKET_START_BYTE;
            pack->header->wifi = AC_PACKET_ANSWER; // для исходящего пакета ставим признак ответа
            pack->header->packet_type = AC_PTYPE_CMD;
            pack->header->body_length = 2; // тело команды 2 байта
            pack->body = &(pack->data[AC_HEADER_SIZE]);
            pack->body[0] = AC_CMD_STATUS_SMALL;
            pack->body[1] = 0x01; // он всегда 0x01
            pack->bytesLoaded = AC_HEADER_SIZE + pack->header->body_length + 2;

            // рассчитываем и записываем в пакет CRC
            pack->crc = (packet_crc_t *)&(pack->data[AC_HEADER_SIZE + pack->header->body_length]);
            _setCRC16(pack);
        }

        void AirCon::_fillStatusBig(packet_t *pack)
        {
            // по умолчанию заполняем исходящий пакет
            if (pack == nullptr)
                pack = &_outPacket;

            // присваиваем параметры пакета
            pack->msec = millis();
            pack->header->start_byte = AC_PACKET_START_BYTE;
            pack->header->wifi = AC_PACKET_ANSWER; // для исходящего пакета ставим признак ответа
            pack->header->packet_type = AC_PTYPE_CMD;
            pack->header->body_length = 2; // тело команды 2 байта
            pack->body = &(pack->data[AC_HEADER_SIZE]);
            pack->body[0] = AC_CMD_STATUS_BIG;
            pack->body[1] = 0x01; // он всегда 0x01
            pack->bytesLoaded = AC_HEADER_SIZE + pack->header->body_length + 2;

            // рассчитываем и записываем в пакет CRC
            pack->crc = (packet_crc_t *)&(pack->data[AC_HEADER_SIZE + pack->header->body_length]);
            _setCRC16(pack);
        }

        void AirCon::_applyCommandToPacket(packet_t *pack, const ac_state_t *cmd)
        {
            if (cmd == nullptr)
                return;

            // целевая температура кондиционера
            if (cmd->temp_target_matter)
            {
                float temp_target = _temp_target_normalise(cmd->temp_target);
                long temp_tenths = lroundf(temp_target * 10.0f);
                uint8_t temp_int = static_cast<uint8_t>(temp_tenths / 10);
                uint8_t temp_frac = static_cast<uint8_t>(temp_tenths % 10);

                // целая часть температуры
                pack->body[2] = (pack->body[2] & ~AC_TEMP_TARGET_INT_PART_MASK) | ((temp_int - 8) << 3);

                // дробная часть температуры
                if (temp_frac >= 5)
                {
                    pack->body[4] = (pack->body[4] | AC_TEMP_TARGET_FRAC_PART_MASK);
                }
                else
                {
                    pack->body[4] = (pack->body[4] & ~AC_TEMP_TARGET_FRAC_PART_MASK);
                }
                pack->body[14] = temp_frac;
            }

            // значение ограничения мощности инвертора
            if ((cmd->power_lim_value != AC_POWLIMVAL_UNTOUCHED))
            {
                uint8_t power_lim_value = _power_limitation_value_normalise(cmd->power_lim_value);
                pack->body[13] = (pack->body[13] & ~AC_POWLIMVAL_MASK) | (power_lim_value & AC_POWLIMVAL_MASK);
            }

            // включение/выключение ограничения мощности инвертора
            if ((cmd->power_lim_state != AC_POWLIMSTAT_UNTOUCHED))
            {
                pack->body[13] = (pack->body[13] & ~AC_POWLIMSTAT_MASK) | (cmd->power_lim_state & AC_POWLIMSTAT_MASK);
            }

            // вертикальные жалюзи
            if (cmd->louver.louver_v != AC_LOUVERV_UNTOUCHED)
            {
                pack->body[2] = (pack->body[2] & ~AC_LOUVERV_MASK) | cmd->louver.louver_v;
            }

            // горизонтальные жалюзи
            if (cmd->louver.louver_h != AC_LOUVERH_UNTOUCHED)
            {
                pack->body[3] = (pack->body[3] & ~AC_LOUVERH_MASK) | cmd->louver.louver_h;
            }

            // скорость вентилятора
            if (cmd->fanSpeed != AC_FANSPEED_UNTOUCHED)
            {
                pack->body[5] = (pack->body[5] & ~AC_FANSPEED_MASK) | cmd->fanSpeed;
            }

            // спец.режимы вентилятора: TURBO
            if (cmd->fanTurbo != AC_FANTURBO_UNTOUCHED)
            {
                pack->body[6] = (pack->body[6] & ~AC_FANTURBO_MASK) | cmd->fanTurbo;
            }

            // спец.режимы вентилятора: MUTE
            if (cmd->fanMute != AC_FANMUTE_UNTOUCHED)
            {
                pack->body[6] = (pack->body[6] & ~AC_FANMUTE_MASK) | cmd->fanMute;
            }

            // режим кондея
            if (cmd->mode != AC_MODE_UNTOUCHED)
            {
                pack->body[7] = (pack->body[7] & ~AC_MODE_MASK) | cmd->mode;
            }
            if (cmd->t_unit != AC_TEMPERATURE_UNIT_UNTOUCHED)
            {
                pack->body[7] = (pack->body[7] & ~AC_TEMPERATURE_UNIT_MASK) | cmd->t_unit;
            }
            if (cmd->sleep != AC_SLEEP_UNTOUCHED)
            {
                pack->body[7] = (pack->body[7] & ~AC_SLEEP_MASK) | cmd->sleep;
            }

            // питание вкл/выкл
            if (cmd->power != AC_POWER_UNTOUCHED)
            {
                pack->body[10] = (pack->body[10] & ~AC_POWER_MASK) | cmd->power;
            }

            // просушка
            if (cmd->clean != AC_CLEAN_UNTOUCHED)
            {
                pack->body[10] = (pack->body[10] & ~AC_CLEAN_MASK) | cmd->clean;
            }

            // ионизатор
            if (cmd->health != AC_HEALTH_UNTOUCHED)
            {
                pack->body[10] = (pack->body[10] & ~AC_HEALTH_MASK) | cmd->health;
            }

            // какой то флаг ионизатора
            if (cmd->health_status != AC_HEALTH_STATUS_UNTOUCHED)
            {
                pack->body[10] = (pack->body[10] & ~AC_HEALTH_STATUS_MASK) | cmd->health_status;
            }

            // дисплей
            if (cmd->display != AC_DISPLAY_UNTOUCHED)
            {
                pack->body[12] = (pack->body[12] & ~AC_DISPLAY_MASK) | cmd->display;
            }

            // антиплесень
            if (cmd->mildew != AC_MILDEW_UNTOUCHED)
            {
                pack->body[12] = (pack->body[12] & ~AC_MILDEW_MASK) | cmd->mildew;
            }
        }

        void AirCon::_fillSetCommand(bool clrPacket, packet_t *pack, const ac_state_t *cmd)
        {
            // по умолчанию заполняем исходящий пакет
            if (pack == nullptr)
                pack = &_outPacket;

            // очищаем пакет, если это указано
            if (clrPacket)
                _clearPacket(pack);

            // присваиваем параметры пакета
            pack->msec = millis();
            pack->header->start_byte = AC_PACKET_START_BYTE;
            pack->header->wifi = AC_PACKET_ANSWER; // для исходящего пакета ставим признак ответа
            pack->header->packet_type = AC_PTYPE_CMD;
            pack->header->body_length = 0x0F; // тело команды 15 (0x0F) байт, как у Small status
            pack->body = &(pack->data[AC_HEADER_SIZE]);
            pack->body[0] = AC_CMD_SET_PARAMS; // устанавливаем параметры
            pack->body[1] = 0x01;              // он всегда 0x01
            pack->bytesLoaded = AC_HEADER_SIZE + pack->header->body_length + 2;

            // заполняем базовыми параметрами из _current_ac_state, затем поверх применяем cmd
            _applyCommandToPacket(pack, &_current_ac_state);
            if (cmd != nullptr && cmd != &_current_ac_state)
                _applyCommandToPacket(pack, cmd);

            // рассчитываем и записываем в пакет CRC один раз
            pack->crc = (packet_crc_t *)&(pack->data[AC_HEADER_SIZE + pack->header->body_length]);
            _setCRC16(pack);
        }

        bool AirCon::sq_requestSmallStatus()
        {
            // если исходящий пакет не пуст, то выходим и ждем освобождения
            if (_outPacket.bytesLoaded > 0)
                return true;

            _fillStatusSmall(&_outPacket);

            // Отчитываемся в лог
            ESP_LOGV(TAG, "Sequence [step %u]: small status request generated:", _sequence_head);
            _debugPrintPacket(&_outPacket, ESPHOME_LOG_LEVEL_VERBOSE, __LINE__);

            // переходим к следующему шагу
            _advanceSequenceStep();
            return true;
        }

        bool AirCon::_isUnsolicitedPeriodicPacket(const packet_t &pkt) const
        {
            return (pkt.header != nullptr &&
                    pkt.header->packet_type == AC_PTYPE_INFO &&
                    pkt.body != nullptr &&
                    pkt.header->body_length >= 2 &&
                    pkt.body[0] == 0x01 &&
                    pkt.body[1] >= 0x20 && pkt.body[1] <= 0x2F &&
                    pkt.body[1] != AC_CMD_STATUS_BIG);
        }

        bool AirCon::sq_controlSmallStatus()
        {
            // если по каким-то причинам нет входящего пакета, значит проверять нам нечего - просто выходим
            if (_inPacket.bytesLoaded == 0)
                return true;

            // Пинги и периодические пакеты игнорируем
            if (_inPacket.header->packet_type == AC_PTYPE_PING || _isUnsolicitedPeriodicPacket(_inPacket))
                return true;

            // проверяем ответ
            bool relevant = true;
            relevant = (relevant && (_inPacket.header->packet_type == AC_PTYPE_INFO));
            relevant = (relevant && (_inPacket.header->body_length == 0x0F));
            relevant = (relevant && (_inPacket.body[0] == 0x01));
            relevant = (relevant && (_inPacket.body[1] == AC_CMD_STATUS_SMALL));

            // если пакет подходит...
            if (relevant)
            {
                // отчитываемся в лог и переходим к следующему шагу
                ESP_LOGV(TAG, "Sequence [step %u]: correct small status packet received", _sequence_head);
                _advanceSequenceStep();
            }
            else
            {
                // если пакет не подходящий, то отчитываемся в лог...
                ESP_LOGW(TAG, "Sequence [step %u]: irrelevant incoming packet", _sequence_head);
                ESP_LOGW(TAG, "Incoming packet:");
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                ESP_LOGW(TAG, "Sequence packet needed: PACKET_TYPE = %02X, CMD = %02X", AC_PTYPE_INFO, AC_CMD_STATUS_SMALL);
                // ...и прерываем последовательность, так как вернем false
            }
            return relevant;
        }

        bool AirCon::sq_requestBigStatus()
        {
            // если исходящий пакет не пуст, то выходим и ждем освобождения
            if (_outPacket.bytesLoaded > 0)
                return true;

            _fillStatusBig(&_outPacket);

            // Отчитываемся в лог
            ESP_LOGV(TAG, "Sequence [step %u]: big status request generated:", _sequence_head);
            _debugPrintPacket(&_outPacket, ESPHOME_LOG_LEVEL_VERBOSE, __LINE__);

            // переходим к следующему шагу
            _advanceSequenceStep();
            return true;
        }

        bool AirCon::sq_controlBigStatus()
        {
            // если по каким-то причинам нет входящего пакета, значит проверять нам нечего - просто выходим
            if (_inPacket.bytesLoaded == 0)
                return true;

            // Пинги и периодические пакеты игнорируем
            if (_inPacket.header->packet_type == AC_PTYPE_PING || _isUnsolicitedPeriodicPacket(_inPacket))
                return true;

            // проверяем ответ
            bool relevant = true;
            relevant = (relevant && (_inPacket.header->packet_type == AC_PTYPE_INFO));
            relevant = (relevant && (_inPacket.header->body_length == 0x18 || _inPacket.header->body_length == 0x19)); // канальник Royal Clima отвечает пакетом длиной 0x19
            relevant = (relevant && (_inPacket.body[0] == 0x01));
            relevant = (relevant && (_inPacket.body[1] == AC_CMD_STATUS_BIG));

            // если пакет подходит...
            if (relevant)
            {
                // отчитываемся в лог и переходим к следующему шагу
                ESP_LOGV(TAG, "Sequence [step %u]: correct big status packet received", _sequence_head);
                _advanceSequenceStep();
            }
            else
            {
                // если пакет не подходящий, то отчитываемся в лог...
                ESP_LOGW(TAG, "Sequence [step %u]: irrelevant incoming packet", _sequence_head);
                ESP_LOGW(TAG, "Incoming packet:");
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                ESP_LOGW(TAG, "Sequence packet needed: PACKET_TYPE = %02X, CMD = %02X", AC_PTYPE_INFO, AC_CMD_STATUS_BIG);
                // ...и прерываем последовательность
            }
            return relevant;
        }

        bool AirCon::sq_requestDoCommand()
        {
            // если исходящий пакет не пуст, то выходим и ждем освобождения
            if (_outPacket.bytesLoaded > 0)
                return true;

            sequence_item_t &curr = _sequence[_sequence_head];
            _fillSetCommand(true, &_outPacket, &curr.cmd);
            _copyPacket(&_last_sent_cmd_packet, &_outPacket);
            _in_flight_cmd = curr.cmd;
            _in_flight_cmd_group_id = curr.group_id;
            _in_flight_cmd_retries_left = curr.retries_left;

            // Отчитываемся в лог
            ESP_LOGV(TAG, "Sequence [step %u]: doCommand request generated:", _sequence_head);
            _debugPrintPacket(&_outPacket, ESPHOME_LOG_LEVEL_VERBOSE, __LINE__);

            // переходим к следующему шагу
            _advanceSequenceStep();
            return true;
        }

        bool AirCon::sq_controlDoCommand()
        {
            // если по каким-то причинам нет входящего пакета, значит проверять нам нечего - просто выходим
            if (_inPacket.bytesLoaded == 0)
                return true;

            // Пинги и периодические пакеты игнорируем
            if (_inPacket.header->packet_type == AC_PTYPE_PING || _isUnsolicitedPeriodicPacket(_inPacket))
                return true;

            // проверяем ответ
            bool relevant = true;
            relevant = (relevant && (_inPacket.header->packet_type == AC_PTYPE_INFO));
            relevant = (relevant && (_inPacket.header->body_length == 0x04));
            relevant = (relevant && (_inPacket.body[0] == 0x01));
            relevant = (relevant && (_inPacket.body[1] == AC_CMD_SET_PARAMS));
            // байты 2 и 3 обычно равны CRC отправленного пакета с командой
            relevant = (relevant && (_last_sent_cmd_packet.crc != nullptr));
            relevant = (relevant && (_inPacket.body[2] == _last_sent_cmd_packet.crc->crc[0]));
            relevant = (relevant && (_inPacket.body[3] == _last_sent_cmd_packet.crc->crc[1]));

            // если пакет подходит, значит можно переходить к следующему шагу
            if (relevant)
            {
                ESP_LOGV(TAG, "Sequence [step %u]: correct doCommand packet received", _sequence_head);
                // команда подтверждена кондиционером — сбрасываем in-flight retry, чтобы сбой финального статуса не повторил SET_PARAMS
                _in_flight_cmd_group_id = 0;
                _in_flight_cmd_retries_left = 0;
                _advanceSequenceStep();
            }
            else
            {
                // если пакет не подходящий, то отчитываемся в лог...
                ESP_LOGW(TAG, "Sequence [step %u]: irrelevant incoming packet", _sequence_head);
                ESP_LOGW(TAG, "Incoming packet:");
                _debugPrintPacket(&_inPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);
                ESP_LOGW(TAG, "Sequence packet needed: PACKET_TYPE = %02X, CMD = %02X", AC_PTYPE_INFO, AC_CMD_SET_PARAMS);
                // ...и прерываем последовательность
            }
            return relevant;
        }

        bool AirCon::sq_requestTestPacket()
        {
            // если исходящий пакет не пуст, то выходим и ждем освобождения
            if (_outPacket.bytesLoaded > 0)
                return true;

            _copyPacket(&_outPacket, &_outTestPacket);

            // Отчитываемся в лог
            ESP_LOGV(TAG, "Sequence [step %u]: Test Packet request generated:", _sequence_head);
            _debugPrintPacket(&_outPacket, ESPHOME_LOG_LEVEL_VERBOSE, __LINE__);

            // переходим к следующему шагу
            _advanceSequenceStep();
            return true;
        }

        bool AirCon::_displaySequence(ac_display dsp)
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "displaySequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            if (dsp == AC_DISPLAY_UNTOUCHED)
                return false; // выходим, чтобы не тратить время

            // формируем команду
            ac_command_t cmd;
            _clearCommand(&cmd); // не забываем очищать, а то будет мусор
            cmd.display = dsp;
            // добавляем команду в последовательность
            if (!commandSequence(&cmd))
                return false;

            ESP_LOGV(TAG, "displaySequence: loaded (display = %02X)", dsp);
            return true;
        }

        void AirCon::initAC(esphome::uart::UARTComponent *parent)
        {
            _dataMillis = millis();
            _clearInPacket();
            _clearOutPacket();
            _clearPingReplyPacket();
            _clearPacket(&_outTestPacket);

            _setStateMachineState(ACSM_IDLE);
            if (parent != nullptr)
                this->set_uart_parent(parent);
            _has_connection = false;
            _last_ping_ms = 0;
            _has_small_status = false;
            _has_big_status = false;
            _timer_inv_ms = 0;
            _last_published_climate = ClimateStateSnapshot{};
#ifdef USE_SWITCH
            switch_display_published_ = false;
            switch_power_limit_published_ = false;
            switch_health_published_ = false;
            switch_antifungus_published_ = false;
            switch_clean_published_ = false;
#endif
            _packet_timeout = Constants::AC_PACKET_TIMEOUT_MIN;

            // заполняем структуру состояния начальными значениями
            _clearCommand((ac_command_t *)&_current_ac_state);

            // очищаем последовательность пакетов
            _clearSequence();

            // выполнена ли уже стартовая последовательность команд (сбор информации о статусе кондея)
            _startupSequenceComplete = false;

            // первоначальная инициализация
            this->preset = climate::CLIMATE_PRESET_NONE;
            this->clear_custom_preset_();
            this->clear_custom_fan_mode_();
            this->mode = climate::CLIMATE_MODE_OFF;
            this->action = climate::CLIMATE_ACTION_IDLE;
            this->fan_mode = climate::CLIMATE_FAN_LOW;
        }

        bool AirCon::is_h_off(uint8_t h)
        {
            return (h == AC_LOUVERH_OFF_AUX) || (h == AC_LOUVERH_OFF_ALTERNATIVE);
        }

        bool AirCon::is_h_swing(uint8_t h)
        {
            return (h == AC_LOUVERH_SWING_LEFTRIGHT);
        }

        bool AirCon::is_v_swing(uint8_t v)
        {
            return (v == AC_LOUVERV_SWING_UPDOWN);
        }

        float AirCon::actual_fan_speed_to_percent(ac_realFan speed)
        {
            // Check if custom percentage is configured for this speed level
            switch (speed) {
                case AC_REAL_FAN_OFF:
                    if (fan_speed_off_percent_ >= 0) return static_cast<float>(fan_speed_off_percent_);
                    return 0.0f;  // OFF is always 0%
                case AC_REAL_FAN_MUTE:
                    if (fan_speed_mute_percent_ >= 0) return static_cast<float>(fan_speed_mute_percent_);
                    break;
                case AC_REAL_FAN_LOW:
                    if (fan_speed_low_percent_ >= 0) return static_cast<float>(fan_speed_low_percent_);
                    break;
                case AC_REAL_FAN_MID:
                    if (fan_speed_mid_percent_ >= 0) return static_cast<float>(fan_speed_mid_percent_);
                    break;
                case AC_REAL_FAN_HIGH:
                    if (fan_speed_high_percent_ >= 0) return static_cast<float>(fan_speed_high_percent_);
                    break;
                case AC_REAL_FAN_TURBO:
                    if (fan_speed_turbo_percent_ >= 0) return static_cast<float>(fan_speed_turbo_percent_);
                    break;
                default:
                    return 0.0f;
            }

            // No custom percentage set, calculate default based on enabled modes
            bool mute_enabled = false;
            bool turbo_enabled = false;
            for (const char* mode : _supported_custom_fan_modes) {
                if (strcmp(mode, Constants::MUTE) == 0) mute_enabled = true;
                if (strcmp(mode, Constants::TURBO) == 0) turbo_enabled = true;
            }

            // Return default percentage based on enabled modes
            if (mute_enabled && turbo_enabled) {
                // Both enabled: MUTE=20%, LOW=40%, MID=60%, HIGH=80%, TURBO=100%
                switch (speed) {
                    case AC_REAL_FAN_MUTE:  return 20.0f;
                    case AC_REAL_FAN_LOW:   return 40.0f;
                    case AC_REAL_FAN_MID:   return 60.0f;
                    case AC_REAL_FAN_HIGH:  return 80.0f;
                    case AC_REAL_FAN_TURBO: return 100.0f;
                    default: return 0.0f;
                }
            } else if (mute_enabled) {
                // MUTE only: MUTE=25%, LOW=50%, MID=75%, HIGH=100%
                switch (speed) {
                    case AC_REAL_FAN_MUTE:  return 25.0f;
                    case AC_REAL_FAN_LOW:   return 50.0f;
                    case AC_REAL_FAN_MID:   return 75.0f;
                    case AC_REAL_FAN_HIGH:  return 100.0f;
                    case AC_REAL_FAN_TURBO: return 100.0f;  // Treat as max
                    default: return 0.0f;
                }
            } else if (turbo_enabled) {
                // TURBO only: LOW=25%, MID=50%, HIGH=75%, TURBO=100%
                switch (speed) {
                    case AC_REAL_FAN_MUTE:  return 25.0f;   // Treat as LOW
                    case AC_REAL_FAN_LOW:   return 25.0f;
                    case AC_REAL_FAN_MID:   return 50.0f;
                    case AC_REAL_FAN_HIGH:  return 75.0f;
                    case AC_REAL_FAN_TURBO: return 100.0f;
                    default: return 0.0f;
                }
            } else {
                // Neither: LOW=33%, MID=67%, HIGH=100%
                switch (speed) {
                    case AC_REAL_FAN_MUTE:  return 33.0f;   // Treat as LOW
                    case AC_REAL_FAN_LOW:   return 33.0f;
                    case AC_REAL_FAN_MID:   return 67.0f;
                    case AC_REAL_FAN_HIGH:  return 100.0f;
                    case AC_REAL_FAN_TURBO: return 100.0f;  // Treat as max
                    default: return 0.0f;
                }
            }
        }

        bool AirCon::hasSequence() const
        {
            return (_sequence_count > 0);
        }

        void AirCon::_publish_climate_if_changed()
        {
            auto float_eq = [](float a, float b) {
                return (std::isnan(a) && std::isnan(b)) || (a == b);
            };
            std::string cur_cfm = this->has_custom_fan_mode() ? std::string(this->get_custom_fan_mode()) : std::string();
            std::string cur_cp = this->has_custom_preset() ? std::string(this->get_custom_preset()) : std::string();

            const auto &prev = _last_published_climate;
            bool changed = !prev.valid ||
                           prev.mode != this->mode ||
                           prev.action != this->action ||
                           prev.fan_mode != this->fan_mode ||
                           prev.custom_fan_mode != cur_cfm ||
                           prev.preset != this->preset ||
                           prev.custom_preset != cur_cp ||
                           prev.swing_mode != this->swing_mode ||
                           !float_eq(prev.target_temperature, this->target_temperature) ||
                           !float_eq(prev.current_temperature, this->current_temperature);

            if (!changed)
                return;

            _last_published_climate.valid = true;
            _last_published_climate.mode = this->mode;
            _last_published_climate.action = this->action;
            _last_published_climate.fan_mode = this->fan_mode;
            _last_published_climate.custom_fan_mode = cur_cfm;
            _last_published_climate.preset = this->preset;
            _last_published_climate.custom_preset = cur_cp;
            _last_published_climate.swing_mode = this->swing_mode;
            _last_published_climate.target_temperature = this->target_temperature;
            _last_published_climate.current_temperature = this->current_temperature;

            this->publish_state();
        }

        void AirCon::_publish_sensor_if_changed(esphome::sensor::Sensor *s, float value)
        {
            if (s == nullptr || std::isnan(value))
                return;
            if (!s->has_state() || s->state != value)
                s->publish_state(value);
        }

        void AirCon::_publish_binary_if_changed(esphome::binary_sensor::BinarySensor *s, bool value)
        {
            if (s == nullptr)
                return;
            if (!s->has_state() || s->state != value)
                s->publish_state(value);
        }

        void AirCon::_publish_text_if_changed(esphome::text_sensor::TextSensor *s, const std::string &value)
        {
            if (s == nullptr)
                return;
            if (!s->has_state() || s->state != value)
                s->publish_state(value);
        }

        void AirCon::stateChanged()
        {
            ESP_LOGV(TAG, "State changed, let's publish it.");

            // экшины кондиционера (информация для пользователя, что кондиционер сейчас делает)
            // рассчитываем только после получения большого пакета (когда известны температуры и скорость вентилятора)
            if (_has_big_status && _show_action)
            {
                if (_is_inverter)
                {
                    // анализ режима для инвертора точнее потому, что использует показания мощности инвертора
                    if (_current_ac_state.inverter_power == 0)
                    { // инвертор выключен
                        _timer_inv_ms = millis();
                        if (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF &&
                            _current_ac_state.power == AC_POWER_OFF)
                        {                                               // внутренний кулер остановлен, кондей выключен
                            this->action = climate::CLIMATE_ACTION_OFF; // значит кондей не работает
                        }
                        else
                        {
                            float delta_temp = _current_ac_state.temp_ambient - static_cast<float>(_current_ac_state.temp_inbound);
                            if (delta_temp > 0.0f && delta_temp < 2.0f &&
                                (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF ||
                                 _current_ac_state.realFanSpeed == AC_REAL_FAN_MUTE))
                            {
                                this->action = climate::CLIMATE_ACTION_DRYING; // ОСУШЕНИЕ
                            }
                            else if (_current_ac_state.realFanSpeed == AC_REAL_FAN_MUTE ||
                                     _current_ac_state.realFanSpeed == AC_REAL_FAN_OFF)
                            {                                                // кулер чуть вертится
                                this->action = climate::CLIMATE_ACTION_IDLE; // кондей в простое
                            }
                            else
                            {
                                this->action = climate::CLIMATE_ACTION_FAN; // другие режимы - вентиляция
                            }
                        }
                    }
                    else if (millis() - _timer_inv_ms > 2000)
                    { // инвертор включен, но нужно дождаться реакции на его включение
                        float delta_temp = _current_ac_state.temp_ambient - static_cast<float>(_current_ac_state.temp_inbound);
                        if (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF ||
                            _current_ac_state.realFanSpeed == AC_REAL_FAN_MUTE)
                        { // медленное вращение
                            if (delta_temp > 0.0f)
                            {                                                  // холодный радиатор
                                this->action = climate::CLIMATE_ACTION_DRYING; // ОСУШЕНИЕ
                            }
                            else
                            { // теплый радиатор, видимо переходный режим
                                this->action = climate::CLIMATE_ACTION_IDLE;
                            }
                        }
                        else
                        {
                            if (delta_temp < -2.0f)
                            { // входящая температура выше комнатной, быстрый фен - ОБОГРЕВ
                                this->action = climate::CLIMATE_ACTION_HEATING;
                            }
                            else if (delta_temp > 2.0f)
                            { // ниже, быстрый фен - ОХЛАЖДЕНИЕ
                                this->action = climate::CLIMATE_ACTION_COOLING;
                            }
                            else
                            { // просто вентиляция
                                this->action = climate::CLIMATE_ACTION_IDLE;
                            }
                        }
                    }
                    else
                    {
                        if (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF ||
                            _current_ac_state.realFanSpeed == AC_REAL_FAN_MUTE)
                        {
                            this->action = climate::CLIMATE_ACTION_IDLE;
                        }
                        else
                        {
                            this->action = climate::CLIMATE_ACTION_FAN; // другие режимы - вентиляция
                        }
                    }
                }
                else
                { // if(_is_inverter)
                    // для on-off сплита рассчет экшена упрощен
                    if (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF &&
                        _current_ac_state.power == AC_POWER_OFF)
                    {
                        this->action = climate::CLIMATE_ACTION_OFF; // значит кондей не работает
                    }
                    else
                    {
                        float delta_temp = _current_ac_state.temp_ambient - static_cast<float>(_current_ac_state.temp_inbound); // разность температуры между комнатной и входящей
                        if (delta_temp > 0.0f && delta_temp < 2.0f &&
                            (_current_ac_state.realFanSpeed == AC_REAL_FAN_OFF ||
                             _current_ac_state.realFanSpeed == AC_REAL_FAN_MUTE))
                        {
                            this->action = climate::CLIMATE_ACTION_DRYING; // ОСУШЕНИЕ
                        }
                        else if (_current_ac_state.realFanSpeed != AC_REAL_FAN_OFF &&
                                 _current_ac_state.realFanSpeed != AC_REAL_FAN_MUTE)
                        {
                            if (delta_temp > 2.0f)
                            {
                                this->action = climate::CLIMATE_ACTION_COOLING;
                            }
                            else if (delta_temp < -2.0f)
                            {
                                this->action = climate::CLIMATE_ACTION_HEATING;
                            }
                            else
                            {
                                this->action = climate::CLIMATE_ACTION_FAN; // другие режимы - вентиляция
                            }
                        }
                        else
                        {
                            this->action = climate::CLIMATE_ACTION_IDLE;
                        }
                    }
                }
            }

            ESP_LOGV(TAG, "Action mode: %i", this->action);

            /*************************** POWER & MODE ***************************/
            if (_has_small_status)
            {
                if (_current_ac_state.power == AC_POWER_ON)
                {
                    switch (_current_ac_state.mode)
                    {
                    case AC_MODE_AUTO:
                        // по факту режим, названный в AUX как AUTO, является режимом HEAT_COOL
                        this->mode = climate::CLIMATE_MODE_HEAT_COOL;
                        break;

                    case AC_MODE_COOL:
                        this->mode = climate::CLIMATE_MODE_COOL;
                        break;

                    case AC_MODE_DRY:
                        this->mode = climate::CLIMATE_MODE_DRY;
                        break;

                    case AC_MODE_HEAT:
                        this->mode = climate::CLIMATE_MODE_HEAT;
                        break;

                    case AC_MODE_FAN:
                        this->mode = climate::CLIMATE_MODE_FAN_ONLY;
                        break;

                    default:
                        ESP_LOGW(TAG, "Warning: unknown air conditioner mode.");
                        break;
                    }
                }
                else
                {
                    this->mode = climate::CLIMATE_MODE_OFF;
                }

                ESP_LOGV(TAG, "Climate mode: %i", this->mode);

                /*************************** FAN SPEED ***************************/
                this->fan_mode = climate::CLIMATE_FAN_OFF;
                switch (_current_ac_state.fanSpeed)
                {
                case AC_FANSPEED_HIGH:
                    this->fan_mode = climate::CLIMATE_FAN_HIGH;
                    break;

                case AC_FANSPEED_MEDIUM:
                    this->fan_mode = climate::CLIMATE_FAN_MEDIUM;
                    break;

                case AC_FANSPEED_LOW:
                    this->fan_mode = climate::CLIMATE_FAN_LOW;
                    break;

                case AC_FANSPEED_AUTO:
                    this->fan_mode = climate::CLIMATE_FAN_AUTO;
                    break;

                default:
                    ESP_LOGW(TAG, "Warning: unknown fan speed.");
                    break;
                }

                ESP_LOGV(TAG, "Climate fan mode: %i", this->fan_mode.has_value() ? static_cast<int>(*this->fan_mode) : -1);

                /*************************** TURBO / MUTE FAN MODE ***************************/
                if (_current_ac_state.fanTurbo == AC_FANTURBO_ON)
                {
                    this->set_custom_fan_mode_(Constants::TURBO);
                }
                else if (_current_ac_state.fanMute == AC_FANMUTE_ON)
                {
                    this->set_custom_fan_mode_(Constants::MUTE);
                }
                else if (this->has_custom_fan_mode())
                {
                    this->clear_custom_fan_mode_();
                }

                ESP_LOGV(TAG, "Climate fan TURBO mode: %i, MUTE mode: %i", _current_ac_state.fanTurbo, _current_ac_state.fanMute);

                //========================  ОТОБРАЖЕНИЕ ПРЕСЕТОВ ================================
                // Явный приоритет: активные рабочие пресеты (SLEEP, HEALTH, CLEAN) не затираются флагом ANTIFUNGUS (mildew),
                // который является независимым битом протокола и может быть постоянно включен.
                if (_current_ac_state.sleep == AC_SLEEP_ON && _current_ac_state.power == AC_POWER_ON)
                {
                    this->clear_custom_preset_();
                    this->preset = climate::CLIMATE_PRESET_SLEEP;
                }
                else if (_current_ac_state.health == AC_HEALTH_ON && _current_ac_state.power == AC_POWER_ON)
                {
                    this->set_custom_preset_(Constants::HEALTH);
                }
                else if (_current_ac_state.clean == AC_CLEAN_ON && _current_ac_state.power == AC_POWER_OFF)
                {
                    this->set_custom_preset_(Constants::CLEAN);
                }
                else if (_current_ac_state.mildew == AC_MILDEW_ON)
                {
                    this->set_custom_preset_(Constants::ANTIFUNGUS);
                }
                else
                {
                    this->clear_custom_preset_();
                    this->preset = climate::CLIMATE_PRESET_NONE;
                }

                /*************************** LOUVERs ***************************/
                this->swing_mode = climate::CLIMATE_SWING_OFF;

                if (_current_ac_state.power == AC_POWER_ON)
                {
                    const uint8_t h = _current_ac_state.louver.louver_h;
                    const uint8_t v = _current_ac_state.louver.louver_v;

                    const bool hSwing = is_h_swing(h);
                    const bool hOff = is_h_off(h);
                    const bool vSwing = is_v_swing(v);

                    if (hSwing && vSwing)
                    {
                        this->swing_mode = climate::CLIMATE_SWING_BOTH;
                    }
                    else if (hSwing)
                    {
                        // Horizontal swings even if vertical is fixed to a position
                        this->swing_mode = climate::CLIMATE_SWING_HORIZONTAL;
                    }
                    else if (vSwing && hOff)
                    {
                        // Vertical swings while horizontal is not swinging
                        this->swing_mode = climate::CLIMATE_SWING_VERTICAL;
                    }
                    else
                    {
                        this->swing_mode = climate::CLIMATE_SWING_OFF;
                    }
                }

                ESP_LOGV(TAG, "Climate swing mode: %i", this->swing_mode);

                /*************************** TARGET TEMPERATURE ***************************/
                this->target_temperature = _current_ac_state.temp_target;
                ESP_LOGV(TAG, "Target temperature: %f", this->target_temperature);
            }

            if (_has_big_status)
            {
                this->current_temperature = _current_ac_state.temp_ambient;
                ESP_LOGV(TAG, "Room temperature: %f", this->current_temperature);
            }

            /*********************************************************************/
            /*************************** PUBLISH STATE ***************************/
            /*********************************************************************/
            this->publish_all_states();
        }

        void AirCon::publish_all_states()
        {
            this->_publish_climate_if_changed();

            if (_has_big_status)
            {
                // температура в комнате
                _publish_sensor_if_changed(sensor_indoor_temperature_, _current_ac_state.temp_ambient);
                // температура уличного блока
                _publish_sensor_if_changed(sensor_outdoor_temperature_, static_cast<float>(_current_ac_state.temp_outdoor));
                // температура подводящей магистрали
                _publish_sensor_if_changed(sensor_inbound_temperature_, static_cast<float>(_current_ac_state.temp_inbound));
                // температура отводящей магистрали
                _publish_sensor_if_changed(sensor_outbound_temperature_, static_cast<float>(_current_ac_state.temp_outbound));
                // температура компрессора
                _publish_sensor_if_changed(sensor_compressor_temperature_, static_cast<float>(_current_ac_state.temp_compressor));
                // мощность инвертора
                _publish_sensor_if_changed(sensor_inverter_power_, static_cast<float>(_current_ac_state.inverter_power));
                // actual fan speed as percentage
                _publish_sensor_if_changed(sensor_actual_fan_speed_, actual_fan_speed_to_percent(_current_ac_state.realFanSpeed));
                // флаг режима разморозки
                _publish_binary_if_changed(sensor_defrost_, _current_ac_state.defrost);
            }

            if (_has_small_status)
            {
                // положение вертикальных жалюзи
                _publish_sensor_if_changed(sensor_vlouver_state_, static_cast<float>(this->getCurrentVlouverFrontendState()));
                // флаг включенного ограничения мощности инвертора
                _publish_binary_if_changed(sensor_inverter_power_limit_state_, _current_ac_state.power_lim_state == AC_POWLIMSTAT_ON);
                // значение ограничения мощности инвертора
                _publish_sensor_if_changed(sensor_inverter_power_limit_value_, static_cast<float>(_current_ac_state.power_lim_value));
                // состояние дисплея
                bool display_on = (_current_ac_state.display == AC_DISPLAY_ON) ^ this->get_display_inverted();
                _publish_binary_if_changed(sensor_display_, display_on);

#ifdef USE_SWITCH
                if (switch_display_ != nullptr && (!switch_display_published_ || switch_display_->state != display_on))
                {
                    switch_display_published_ = true;
                    switch_display_->publish_state(display_on);
                }
                bool powlim_on = (_current_ac_state.power_lim_state == AC_POWLIMSTAT_ON);
                if (switch_power_limit_ != nullptr && (!switch_power_limit_published_ || switch_power_limit_->state != powlim_on))
                {
                    switch_power_limit_published_ = true;
                    switch_power_limit_->publish_state(powlim_on);
                }
                bool health_on = (_current_ac_state.health == AC_HEALTH_ON);
                if (switch_health_ != nullptr && (!switch_health_published_ || switch_health_->state != health_on))
                {
                    switch_health_published_ = true;
                    switch_health_->publish_state(health_on);
                }
                bool antifungus_on = (_current_ac_state.mildew == AC_MILDEW_ON);
                if (switch_antifungus_ != nullptr && (!switch_antifungus_published_ || switch_antifungus_->state != antifungus_on))
                {
                    switch_antifungus_published_ = true;
                    switch_antifungus_->publish_state(antifungus_on);
                }
                bool clean_on = (_current_ac_state.clean == AC_CLEAN_ON);
                if (switch_clean_ != nullptr && (!switch_clean_published_ || switch_clean_->state != clean_on))
                {
                    switch_clean_published_ = true;
                    switch_clean_->publish_state(clean_on);
                }
#endif
#ifdef USE_SELECT
                if (select_vlouver_ != nullptr)
                {
                    size_t idx = static_cast<size_t>(this->getCurrentVlouverFrontendState());
                    auto cur = select_vlouver_->active_index();
                    if (!cur.has_value() || *cur != idx)
                        select_vlouver_->publish_state(idx);
                }
#endif
#ifdef USE_NUMBER
                if (number_power_limit_ != nullptr && _current_ac_state.power_lim_value != AC_POWLIMVAL_UNTOUCHED)
                {
                    float val = static_cast<float>(_current_ac_state.power_lim_value);
                    if (!number_power_limit_->has_state() || number_power_limit_->state != val)
                        number_power_limit_->publish_state(val);
                }
#endif
            }

            // сенсор состояния пресета сплита
            if (sensor_preset_reporter_ != nullptr)
            {
                std::string state_str;
                if (this->preset == climate::CLIMATE_PRESET_SLEEP)
                {
                    state_str = "SLEEP";
                }
                else if (this->has_custom_preset())
                {
                    state_str = this->get_custom_preset();
                }
                else
                {
                    state_str = "NONE";
                }
                _publish_text_if_changed(sensor_preset_reporter_, state_str);
            }
        }

        void AirCon::dump_config()
        {
            ESP_LOGCONFIG(TAG, "AUX HVAC:");
            ESP_LOGCONFIG(TAG, "  [x] Firmware version: %s", Constants::AC_FIRMWARE_VERSION);
            ESP_LOGCONFIG(TAG, "  [x] Period: %" PRIu32 "ms", this->get_period());
            ESP_LOGCONFIG(TAG, "  [x] Show action: %s", TRUEFALSE(this->get_show_action()));
            ESP_LOGCONFIG(TAG, "  [x] Display inverted: %s", TRUEFALSE(this->get_display_inverted()));
            ESP_LOGCONFIG(TAG, "  [x] Optimistic: %s", TRUEFALSE(this->get_optimistic()));
            ESP_LOGCONFIG(TAG, "  [x] Packet timeout: %" PRIu32 "ms", this->get_packet_timeout());
            ESP_LOGCONFIG(TAG, "  [x] Connection timeout: %" PRIu32 "ms", this->get_connection_timeout());
            ESP_LOGCONFIG(TAG, "  [x] Packet logging: %s", TRUEFALSE(this->get_packet_logging()));


            ESP_LOGCONFIG(TAG, "  [?] Is inverter %s", millis() > _update_period + 1000 ? YESNO(_is_inverter) : "pending...");
            LOG_SENSOR("  ", "Inverter Power", this->sensor_inverter_power_);
            LOG_SENSOR("  ", "Inverter Power Limit Value", this->sensor_inverter_power_limit_value_);
            LOG_BINARY_SENSOR("  ", "Inverter Power Limit State", this->sensor_inverter_power_limit_state_);
            LOG_SENSOR("  ", "Indoor Temperature", this->sensor_indoor_temperature_);
            LOG_SENSOR("  ", "Outdoor Temperature", this->sensor_outdoor_temperature_);
            LOG_SENSOR("  ", "Inbound Temperature", this->sensor_inbound_temperature_);
            LOG_SENSOR("  ", "Outbound Temperature", this->sensor_outbound_temperature_);
            LOG_SENSOR("  ", "Compressor Temperature", this->sensor_compressor_temperature_);
            LOG_SENSOR("  ", "Actual Fan Speed", this->sensor_actual_fan_speed_);
            LOG_SENSOR("  ", "Vertical Louver State", this->sensor_vlouver_state_);
            LOG_BINARY_SENSOR("  ", "Defrost Status", this->sensor_defrost_);
            LOG_BINARY_SENSOR("  ", "Display", this->sensor_display_);
            LOG_BINARY_SENSOR("  ", "Connection State", this->sensor_connection_state_);
            LOG_TEXT_SENSOR("  ", "Preset Reporter", this->sensor_preset_reporter_);
#ifdef USE_SWITCH
            LOG_SWITCH("  ", "Display Switch", this->switch_display_);
            LOG_SWITCH("  ", "Power Limit Switch", this->switch_power_limit_);
            LOG_SWITCH("  ", "Health Switch", this->switch_health_);
            LOG_SWITCH("  ", "Antifungus Switch", this->switch_antifungus_);
            LOG_SWITCH("  ", "Clean Switch", this->switch_clean_);
#endif
#ifdef USE_SELECT
            LOG_SELECT("  ", "Vertical Louver Select", this->select_vlouver_);
#endif
#ifdef USE_NUMBER
            LOG_NUMBER("  ", "Power Limit Number", this->number_power_limit_);
#endif
            this->dump_traits_(TAG);
        }

        void AirCon::control(const esphome::climate::ClimateCall &call)
        {
            bool hasCommand = false;
            ac_command_t cmd;

            _clearCommand(&cmd); // не забываем очищать, а то будет мусор

            // отложенные оптимистичные обновления, применяемые только при успешной постановке команды и optimistic == true
            optional<ClimateMode> opt_mode;
            optional<ClimateFanMode> opt_fan_mode;
            const char *opt_custom_fan_mode = nullptr;
            optional<ClimatePreset> opt_preset;
            const char *opt_custom_preset = nullptr;
            optional<ClimateSwingMode> opt_swing_mode;
            optional<float> opt_target_temp;

            // User requested mode change
            if (call.get_mode().has_value())
            {
                ClimateMode mode = *call.get_mode();

                switch (mode)
                {
                case climate::CLIMATE_MODE_OFF:
                    hasCommand = true;
                    cmd.power = AC_POWER_OFF;


                    opt_mode = mode;
                    break;

                case climate::CLIMATE_MODE_COOL:
                    hasCommand = true;
                    cmd.power = AC_POWER_ON;
                    cmd.mode = AC_MODE_COOL;


                    opt_mode = mode;
                    break;

                case climate::CLIMATE_MODE_HEAT:
                    hasCommand = true;
                    cmd.power = AC_POWER_ON;
                    cmd.mode = AC_MODE_HEAT;


                    opt_mode = mode;
                    break;

                case climate::CLIMATE_MODE_HEAT_COOL:
                    hasCommand = true;
                    cmd.power = AC_POWER_ON;
                    cmd.mode = AC_MODE_AUTO;


                    opt_mode = mode;
                    break;

                case climate::CLIMATE_MODE_FAN_ONLY:
                    hasCommand = true;
                    cmd.power = AC_POWER_ON;
                    cmd.mode = AC_MODE_FAN;


                    cmd.sleep = AC_SLEEP_OFF;
                    opt_mode = mode;
                    break;

                case climate::CLIMATE_MODE_DRY:
                    hasCommand = true;
                    cmd.power = AC_POWER_ON;
                    cmd.mode = AC_MODE_DRY;


                    cmd.fanTurbo = AC_FANTURBO_OFF; // зависимость от режима DRY
                    cmd.sleep = AC_SLEEP_OFF;       // зависимость от режима DRY
                    opt_mode = mode;
                    break;

                // другие возможные значения (чтоб не забыть)
                // case climate::CLIMATE_MODE_AUTO:        // этот режим в будущем можно будет использовать для автоматического пресета (ПИД-регулятора, например)
                default:
                    break;
                }
            }

            // Эффективные режим и питание с учётом изменений в текущем вызове
            const ac_mode effective_mode = (cmd.mode != AC_MODE_UNTOUCHED) ? cmd.mode : _current_ac_state.mode;
            const ac_power effective_power = (cmd.power != AC_POWER_UNTOUCHED) ? cmd.power : _current_ac_state.power;

            // User requested fan_mode change
            if (call.get_fan_mode().has_value())
            {
                ClimateFanMode fanmode = *call.get_fan_mode();

                switch (fanmode)
                {
                case climate::CLIMATE_FAN_AUTO:
                    hasCommand = true;
                    cmd.fanSpeed = AC_FANSPEED_AUTO;
                    cmd.fanTurbo = AC_FANTURBO_OFF;
                    cmd.fanMute = AC_FANMUTE_OFF;
                    opt_fan_mode = fanmode;
                    break;

                case climate::CLIMATE_FAN_LOW:
                    hasCommand = true;
                    cmd.fanSpeed = AC_FANSPEED_LOW;
                    cmd.fanTurbo = AC_FANTURBO_OFF;
                    cmd.fanMute = AC_FANMUTE_OFF;
                    opt_fan_mode = fanmode;
                    break;

                case climate::CLIMATE_FAN_MEDIUM:
                    hasCommand = true;
                    cmd.fanSpeed = AC_FANSPEED_MEDIUM;
                    cmd.fanTurbo = AC_FANTURBO_OFF;
                    cmd.fanMute = AC_FANMUTE_OFF;
                    opt_fan_mode = fanmode;
                    break;

                case climate::CLIMATE_FAN_HIGH:
                    hasCommand = true;
                    cmd.fanSpeed = AC_FANSPEED_HIGH;
                    cmd.fanTurbo = AC_FANTURBO_OFF;
                    cmd.fanMute = AC_FANMUTE_OFF;
                    opt_fan_mode = fanmode;
                    break;

                // другие возможные значения (чтобы не забыть)
                // case climate::CLIMATE_FAN_ON:
                // case climate::CLIMATE_FAN_OFF:
                // case climate::CLIMATE_FAN_MIDDLE:
                // case climate::CLIMATE_FAN_FOCUS:
                // case climate::CLIMATE_FAN_DIFFUSE:
                default:
                    break;
                }
            }
            else if (call.has_custom_fan_mode())
            {
                auto custom_fan_mode = call.get_custom_fan_mode();
                if (custom_fan_mode == Constants::TURBO)
                {
                    // TURBO fan mode is suitable in COOL and HEAT modes.
                    // Other modes don't accept TURBO fan mode.
                    hasCommand = true;
                    cmd.fanTurbo = AC_FANTURBO_ON;
                    cmd.fanMute = AC_FANMUTE_OFF;
                    opt_custom_fan_mode = Constants::TURBO;
                }
                else if (custom_fan_mode == Constants::MUTE)
                {
                    // MUTE fan mode is suitable in FAN mode only for Rovex air conditioner.
                    // In COOL mode AC receives command without any changes.
                    // May be other AUX-based air conditioners do the same.
                    hasCommand = true;
                    cmd.fanMute = AC_FANMUTE_ON;
                    cmd.fanTurbo = AC_FANTURBO_OFF;
                    opt_custom_fan_mode = Constants::MUTE;
                }
            }

            // Пользователь выбрал пресет
            if (call.get_preset().has_value())
            {
                ClimatePreset preset = *call.get_preset();

                switch (preset)
                {
                case climate::CLIMATE_PRESET_SLEEP:
                    // Ночной режим (SLEEP).
                    // По инструкциям комбинируется только с режимами COOL и HEAT. Автоматически выключается через 7 часов.
                    // Brokly: вроде как работает еще и с AUTO и DRY
                    if (effective_mode == AC_MODE_COOL ||
                        effective_mode == AC_MODE_HEAT ||
                        effective_mode == AC_MODE_DRY ||
                        effective_mode == AC_MODE_AUTO)
                    {
                        hasCommand = true;
                        cmd.sleep = AC_SLEEP_ON;
                        cmd.health = AC_HEALTH_OFF; // для логики пресетов
                        cmd.health_status = AC_HEALTH_STATUS_OFF;
                        opt_preset = preset;
                    }
                    else
                    {
                        ESP_LOGW(TAG, "SLEEP preset is suitable in COOL, HEAT, DRY, and AUTO modes only.");
                    }
                    break;

                case climate::CLIMATE_PRESET_NONE:
                    // выбран пустой пресет, сбрасываем все настройки
                    hasCommand = true;
                    cmd.health = AC_HEALTH_OFF;
                    // cmd.health_status = AC_HEALTH_STATUS_OFF;   // GK: не нужно ставить, т.к. этот флаг устанавливается самим сплитом
                    cmd.sleep = AC_SLEEP_OFF;
                    cmd.mildew = AC_MILDEW_OFF;
                    cmd.clean = AC_CLEAN_OFF;
                    opt_preset = preset;

                    ESP_LOGV(TAG, "Clear all builtin presets.");
                    break;
                default:
                    // никакие другие встроенные пресеты не поддерживаются
                    ESP_LOGV(TAG, "Preset %02X is unsupported.", preset);
                    break;
                }
            }
            else if (call.has_custom_preset())
            {
                auto custom_preset = call.get_custom_preset();
                if (custom_preset == Constants::CLEAN)
                {
                    // режим очистки кондиционера, включается (или должен включаться) при AC_POWER_OFF
                    if (effective_power == AC_POWER_OFF)
                    {
                        hasCommand = true;
                        cmd.clean = AC_CLEAN_ON;
                        cmd.mildew = AC_MILDEW_OFF;
                        opt_custom_preset = Constants::CLEAN;
                    }
                    else
                    {
                        ESP_LOGW(TAG, "CLEAN preset is suitable in POWER_OFF mode only.");
                    }
                }
                else if (custom_preset == Constants::HEALTH)
                {
                    if (effective_power == AC_POWER_ON)
                    {
                        hasCommand = true;
                        cmd.health = AC_HEALTH_ON;
                        cmd.fanTurbo = AC_FANTURBO_OFF;
                        cmd.fanMute = AC_FANMUTE_OFF;
                        cmd.sleep = AC_SLEEP_OFF;

                        if (effective_mode == AC_MODE_COOL ||
                            effective_mode == AC_MODE_HEAT ||
                            effective_mode == AC_MODE_AUTO)
                        {
                            cmd.fanSpeed = AC_FANSPEED_AUTO; // зависимость от health
                        }
                        else if (effective_mode == AC_MODE_FAN)
                        {
                            cmd.fanSpeed = AC_FANSPEED_MEDIUM; // зависимость от health
                        }
                        opt_custom_preset = Constants::HEALTH;
                    }
                    else
                    {
                        ESP_LOGW(TAG, "HEALTH preset is suitable in POWER_ON mode only.");
                    }
                }
                else if (custom_preset == Constants::ANTIFUNGUS)
                {
                    cmd.mildew = AC_MILDEW_ON;
                    cmd.clean = AC_CLEAN_OFF; // для логики пресетов

                    hasCommand = true;
                    opt_custom_preset = Constants::ANTIFUNGUS;
                }
            }

            // User requested swing_mode change
            if (call.get_swing_mode().has_value())
            {
                ClimateSwingMode swingmode = *call.get_swing_mode();

                switch (swingmode)
                {
                // The protocol allows other combinations for SWING.
                // For example "turn the louvers to the desired position or "spread to the sides" / "concentrate in the center".
                // But the ROVEX IR-remote does not provide this features. Therefore this features haven't been tested.
                // May be suitable for other models of AUX-based ACs.
                case climate::CLIMATE_SWING_OFF:
                    // Stop BOTH axes, but don't disturb vertical if it was already fixed (2..6)
                    cmd.louver.louver_h = AC_LOUVERH_OFF_ALTERNATIVE;
                    if (_current_ac_state.louver.louver_v == AC_LOUVERV_SWING_UPDOWN) {
                        // If vertical was swinging, stop it.
                        cmd.louver.louver_v = AC_LOUVERV_OFF;
                    } else {
                        // Keep existing fixed position (2..6).
                        cmd.louver.louver_v = _current_ac_state.louver.louver_v;
                    }

                    hasCommand = true;
                    opt_swing_mode = swingmode;
                    break;

                case climate::CLIMATE_SWING_BOTH:
                    cmd.louver.louver_h = AC_LOUVERH_SWING_LEFTRIGHT;
                    cmd.louver.louver_v = AC_LOUVERV_SWING_UPDOWN;
                    hasCommand = true;
                    opt_swing_mode = swingmode;
                    break;

                case climate::CLIMATE_SWING_VERTICAL:
                    cmd.louver.louver_h = AC_LOUVERH_OFF_ALTERNATIVE;
                    cmd.louver.louver_v = AC_LOUVERV_SWING_UPDOWN;
                    hasCommand = true;
                    opt_swing_mode = swingmode;
                    break;

                case climate::CLIMATE_SWING_HORIZONTAL:
                    cmd.louver.louver_h = AC_LOUVERH_SWING_LEFTRIGHT;
                    // Stop vertical only if it was swinging; otherwise preserve prior fixed position
                    if (_current_ac_state.louver.louver_v == AC_LOUVERV_SWING_UPDOWN) {
                        cmd.louver.louver_v = AC_LOUVERV_OFF;
                    } else {
                        cmd.louver.louver_v = _current_ac_state.louver.louver_v;
                    }
                    hasCommand = true;
                    opt_swing_mode = swingmode;
                    break;
                }
            }

            // User requested target temperature change
            if (call.get_target_temperature().has_value())
            {
                // выставлять температуру в режиме FAN не нужно
                if (effective_mode != AC_MODE_FAN)
                {
                    hasCommand = true;
                    cmd.temp_target = _temp_target_normalise(*call.get_target_temperature()); // Send target temp to climate
                    cmd.temp_target_matter = true;
                    opt_target_temp = cmd.temp_target;
                }
            }

            if (hasCommand && commandSequence(&cmd))
            {
                if (this->get_optimistic())
                {
                    if (opt_mode.has_value())
                        this->mode = *opt_mode;
                    if (opt_fan_mode.has_value())
                    {
                        this->clear_custom_fan_mode_();
                        this->fan_mode = *opt_fan_mode;
                    }
                    else if (opt_custom_fan_mode != nullptr)
                    {
                        this->set_custom_fan_mode_(opt_custom_fan_mode);
                    }
                    if (opt_preset.has_value())
                    {
                        this->clear_custom_preset_();
                        this->preset = *opt_preset;
                    }
                    else if (opt_custom_preset != nullptr)
                    {
                        this->set_custom_preset_(opt_custom_preset);
                    }
                    if (opt_swing_mode.has_value())
                        this->swing_mode = *opt_swing_mode;
                    if (opt_target_temp.has_value())
                        this->target_temperature = *opt_target_temp;

                    this->publish_all_states(); // Publish updated state
                }

            }
        }

        esphome::climate::ClimateTraits AirCon::traits()
        {
            return _traits;
        }

        bool AirCon::getStatusSmall()
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "getStatusSmall: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            // есть ли место на запрос в последовательности команд?
            if (_getFreeSequenceSpace() < 2)
            {
                ESP_LOGW(TAG, "getStatusSmall: not enough space in command sequence. Sequence steps doesn't loaded.");
                return false;
            }

            if (!_enqueueStatusSmall(_allocSequenceGroup()))
                return false;

            ESP_LOGV(TAG, "getStatusSmall: loaded to sequence");
            return true;
        }

        bool AirCon::getStatusBig()
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "getStatusBig: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            // есть ли место на запрос в последовательности команд?
            if (_getFreeSequenceSpace() < 2)
            {
                ESP_LOGW(TAG, "getStatusBig: not enough space in command sequence. Sequence steps doesn't loaded.");
                return false;
            }

            if (!_enqueueStatusBig(_allocSequenceGroup()))
                return false;

            ESP_LOGV(TAG, "getStatusBig: loaded to sequence");
            return true;
        }

        bool AirCon::getStatusBigAndSmall()
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "getStatusBigAndSmall: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            // проверяем наличие места под все 4 шага заранее, чтобы не оставлять частичную последовательность
            if (_getFreeSequenceSpace() < 4)
            {
                ESP_LOGW(TAG, "getStatusBigAndSmall: not enough space in command sequence. Sequence steps doesn't loaded.");
                return false;
            }

            uint8_t group_id = _allocSequenceGroup();
            if (!_enqueueStatusSmall(group_id))
            {
                ESP_LOGW(TAG, "getStatusBigAndSmall: error with small status sequence.");
                return false;
            }

            if (!_enqueueStatusBig(group_id))
            {
                ESP_LOGW(TAG, "getStatusBigAndSmall: error with big status sequence.");
                return false;
            }

            ESP_LOGV(TAG, "getStatusBigAndSmall: loaded to sequence");
            return true;
        }

        bool AirCon::startupSequence()
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "startupSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            // по сути на старте надо получить от кондиционера два статуса
            if (!getStatusBigAndSmall())
            {
                ESP_LOGW(TAG, "startupSequence: error with big&small status sequence.");
                return false;
            };

            ESP_LOGV(TAG, "startupSequence: loaded to sequence");
            return true;
        }

        bool AirCon::_enqueueCommandSequence(const ac_command_t *cmd, uint8_t retries_left)
        {
            // проверяем наличие места под все 6 шагов заранее, чтобы не оставлять частичную последовательность
            if (_getFreeSequenceSpace() < 6)
            {
                ESP_LOGW(TAG, "commandSequence: not enough space in command sequence. Sequence steps doesn't loaded.");
                return false;
            }

            uint8_t group_id = _allocSequenceGroup();

            // добавление начального запроса маленького статусного пакета в последовательность команд
            if (!_enqueueStatusSmall(group_id))
            {
                ESP_LOGW(TAG, "commandSequence: error with first small status sequence.");
                return false;
            }

            /*************************************** set params request ***********************************************/
            if (!_addSequenceFuncStep(&AirCon::sq_requestDoCommand, cmd, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id, retries_left))
            {
                ESP_LOGW(TAG, "commandSequence: request sequence step fail.");
                return false;
            }
            /*************************************** set params control ***********************************************/
            if (!_addSequenceFuncStep(&AirCon::sq_controlDoCommand, nullptr, AC_SEQUENCE_DEFAULT_TIMEOUT, group_id, 0))
            {
                ESP_LOGW(TAG, "commandSequence: control sequence step fail.");
                return false;
            }
            /**************************************************************************************/

            // добавление финального запроса маленького статусного пакета в последовательность команд
            if (!_enqueueStatusSmall(group_id))
            {
                ESP_LOGW(TAG, "commandSequence: error with last small status sequence.");
                return false;
            }

            ESP_LOGV(TAG, "commandSequence: loaded to sequence");
            return true;
        }

        bool AirCon::commandSequence(const ac_command_t *cmd)
        {
            if (cmd == nullptr)
                return false;

            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "commandSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            // если в очереди уже есть ещё не запущенный шаг SET_PARAMS, объединяем изменения в него
            // это избегает лишних UART-транзакций и повторных писков кондиционера при быстрых кликах в UI
            for (uint8_t offset = _sequence_count; offset > 0; offset--)
            {
                uint8_t idx = (_sequence_head + offset - 1) % AC_SEQUENCE_MAX_LEN;
                sequence_item_t &item = _sequence[idx];
                if (item.item_type == AC_SIT_FUNC && item.func == &AirCon::sq_requestDoCommand && !item.started)
                {
                    _mergeCommand(item.cmd, *cmd);
                    ESP_LOGV(TAG, "commandSequence: coalesced into pending SET_PARAMS step %u", idx);
                    return true;
                }
            }

            return _enqueueCommandSequence(cmd, 1);
        }

        bool AirCon::powerSequence(ac_power pwr)
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "powerSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            if (pwr == AC_POWER_UNTOUCHED)
                return false; // выходим, чтобы не тратить время

            // формируем команду
            ac_command_t cmd;
            _clearCommand(&cmd); // не забываем очищать, а то будет мусор
            cmd.power = pwr;
            // добавляем команду в последовательность
            if (!commandSequence(&cmd))
                return false;

            ESP_LOGV(TAG, "powerSequence: loaded (power = %02X)", pwr);
            return true;
        }

        bool AirCon::displayOffSequence()
        {
            ac_display dsp = AC_DISPLAY_OFF;
            if (this->get_display_inverted())
                dsp = AC_DISPLAY_ON;
            return _displaySequence(dsp);
        }

        bool AirCon::displayOnSequence()
        {
            ac_display dsp = AC_DISPLAY_ON;
            if (this->get_display_inverted())
                dsp = AC_DISPLAY_OFF;
            return _displaySequence(dsp);
        }

        bool AirCon::healthSequence(bool enable)
        {
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "healthSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            ac_command_t cmd;
            _clearCommand(&cmd);
            cmd.health = enable ? AC_HEALTH_ON : AC_HEALTH_OFF;
            if (!commandSequence(&cmd))
                return false;
            ESP_LOGV(TAG, "healthSequence: loaded (enable = %s)", TRUEFALSE(enable));
            return true;
        }

        bool AirCon::antifungusSequence(bool enable)
        {
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "antifungusSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            ac_command_t cmd;
            _clearCommand(&cmd);
            cmd.mildew = enable ? AC_MILDEW_ON : AC_MILDEW_OFF;
            if (!commandSequence(&cmd))
                return false;
            ESP_LOGV(TAG, "antifungusSequence: loaded (enable = %s)", TRUEFALSE(enable));
            return true;
        }

        bool AirCon::cleanSequence(bool enable)
        {
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "cleanSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            if (enable && _current_ac_state.power != AC_POWER_OFF)
            {
                ESP_LOGW(TAG, "cleanSequence: CLEAN is suitable in POWER_OFF mode only.");
                return false;
            }
            ac_command_t cmd;
            _clearCommand(&cmd);
            cmd.clean = enable ? AC_CLEAN_ON : AC_CLEAN_OFF;
            if (!commandSequence(&cmd))
                return false;
            ESP_LOGV(TAG, "cleanSequence: loaded (enable = %s)", TRUEFALSE(enable));
            return true;
        }

        bool AirCon::sendTestPacket(const std::vector<uint8_t> &data)
        {
            if (data.size() < AC_HEADER_SIZE)
            {
                ESP_LOGE(TAG, "sendTestPacket: packet too short (%zu < %d bytes).", data.size(), AC_HEADER_SIZE);
                return false;
            }

            // нет смысла в отправке, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "sendTestPacket: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            // очищаем пакет
            _clearPacket(&_outTestPacket);

            // копируем данные в пакет
            uint8_t i = 0;
            for (uint8_t n : data)
            {
                // всё, что не влезет в буфер - игнорируем
                if (i >= AC_BUFFER_SIZE)
                {
                    ESP_LOGE(TAG, "sendTestPacket: buffer size = %d, data length = %zu. Extra data was omitted.", AC_BUFFER_SIZE, data.size());
                    break;
                }
                // что влезает - копируем в буфер
                _outTestPacket.data[i] = n;
                i++;
            }

            // на всякий случай указываем правильные некоторые байты:
            //    - установим стартовый байт
            _outTestPacket.header->start_byte = AC_PACKET_START_BYTE;
            //    - установим длину тела, если она больше возможной для нашего буфера
            if (_outTestPacket.header->body_length > AC_MAX_BODY_SIZE)
                _outTestPacket.header->body_length = AC_MAX_BODY_SIZE;

            _outTestPacket.msec = millis();
            _outTestPacket.body = (_outTestPacket.header->body_length > 0) ? &(_outTestPacket.data[AC_HEADER_SIZE]) : nullptr;
            _outTestPacket.bytesLoaded = AC_HEADER_SIZE + _outTestPacket.header->body_length + AC_CRC_SIZE;

            // рассчитываем и записываем в пакет CRC
            _outTestPacket.crc = (packet_crc_t *)&(_outTestPacket.data[AC_HEADER_SIZE + _outTestPacket.header->body_length]);
            _setCRC16(&_outTestPacket);

            ESP_LOGW(TAG, "sendTestPacket: test packet loaded:");
            _debugPrintPacket(&_outTestPacket, ESPHOME_LOG_LEVEL_WARN, __LINE__);

            // ниже блок добавления отправки пакета в последовательность команд
            //*****************************************************************
            // есть ли место на запрос в последовательности команд?
            if (_getFreeSequenceSpace() < 1)
            {
                ESP_LOGW(TAG, "sendTestPacket: not enough space in command sequence. Sequence steps doesn't loaded.");
                return false;
            }

            /*************************************** sendTestPacket request ***********************************************/
            if (!_addSequenceFuncStep(&AirCon::sq_requestTestPacket))
            {
                ESP_LOGW(TAG, "sendTestPacket: sendTestPacket request sequence step fail.");
                return false;
            }
            /**************************************************************************************/

            ESP_LOGV(TAG, "sendTestPacket: loaded to sequence");

            return true;
        }

        bool AirCon::powerLimitationSetSequence(uint8_t power_limit, bool set_on)
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "powerLimitationSetSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            if (!this->_is_inverter)
            { // если кондиционер не инверторный, то выходим
                ESP_LOGW(TAG, "powerLimitationSetSequence: unsupported for noninverter AC.");
                return false;
            }

            if (power_limit != this->_power_limitation_value_normalise(power_limit))
            {
                ESP_LOGW(TAG, "powerLimitationSetSequence: incorrect power limit value.");
                return false;
            }

            // формируем команду
            ac_command_t cmd;
            _clearCommand(&cmd); // не забываем очищать, а то будет мусор
            cmd.power_lim_value = power_limit;
            if (set_on)
            {
                cmd.power_lim_state = AC_POWLIMSTAT_ON;
            }
            // добавляем команду в последовательность
            if (!commandSequence(&cmd))
                return false;

            if (set_on)
            {
                ESP_LOGV(TAG, "powerLimitationSetSequence: loaded (state = %02X, power limit = %02X)", cmd.power_lim_state, power_limit);
            }
            else
            {
                ESP_LOGV(TAG, "powerLimitationSetSequence: loaded (power limit = %02X)", power_limit);
            }
            return true;
        }

        bool AirCon::powerLimitationOnOffSequence(bool enable_limit)
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "powerLimitationOnOffSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }

            if (!this->_is_inverter)
            {
                ESP_LOGW(TAG, "powerLimitationOnSequence: unsupported for noninverter AC.");
                return false; // если кондиционер не инверторный, то выходим
            }

            // формируем команду
            ac_command_t cmd;
            _clearCommand(&cmd); // не забываем очищать, а то будет мусор
            if (enable_limit)
            {
                cmd.power_lim_state = AC_POWLIMSTAT_ON; // включить ограничение мощности
            }
            else
            {
                cmd.power_lim_state = AC_POWLIMSTAT_OFF; // отключить ограничение мощности
            }
            // добавляем команду в последовательность
            if (!commandSequence(&cmd))
                return false;

            ESP_LOGV(TAG, "powerLimitationOnOffSequence: loaded (state = %02X)", cmd.power_lim_state);
            return true;
        }

        bool AirCon::powerLimitationOnSequence()
        {
            return powerLimitationOnOffSequence(true);
        }

        bool AirCon::powerLimitationOnSequence(uint8_t power_limit)
        {
            return powerLimitationSetSequence(power_limit, true);
        }

        bool AirCon::powerLimitationOffSequence()
        {
            return powerLimitationOnOffSequence(false);
        }

        ac_vlouver_frontend AirCon::AUXvlouverToVlouverFrontend(const ac_louver_V vLouver)
        {
            switch (vLouver)
            {
            case AC_LOUVERV_SWING_UPDOWN:
                return AC_VLOUVER_FRONTEND_SWING;

            case AC_LOUVERV_OFF:
                return AC_VLOUVER_FRONTEND_STOP;

            case AC_LOUVERV_SWING_TOP:
                return AC_VLOUVER_FRONTEND_TOP;

            case AC_LOUVERV_SWING_MIDDLE_ABOVE:
                return AC_VLOUVER_FRONTEND_MIDDLE_ABOVE;

            case AC_LOUVERV_SWING_MIDDLE:
                return AC_VLOUVER_FRONTEND_MIDDLE;

            case AC_LOUVERV_SWING_MIDDLE_BELOW:
                return AC_VLOUVER_FRONTEND_MIDDLE_BELOW;

            case AC_LOUVERV_SWING_BOTTOM:
                return AC_VLOUVER_FRONTEND_BOTTOM;

            default:
                ESP_LOGD(TAG, "AUXvlouverToVlouverFrontend: unknown vertical louver state = %u", vLouver);
                return AC_VLOUVER_FRONTEND_STOP;
            }
        }

        ac_vlouver_frontend AirCon::getCurrentVlouverFrontendState()
        {
            return AUXvlouverToVlouverFrontend(_current_ac_state.louver.louver_v);
        }

        ac_louver_V AirCon::vlouverFrontendToAUXvlouver(const ac_vlouver_frontend vLouver)
        {
            switch (vLouver)
            {
            case AC_VLOUVER_FRONTEND_SWING:
                return AC_LOUVERV_SWING_UPDOWN;

            case AC_VLOUVER_FRONTEND_STOP:
                return AC_LOUVERV_OFF;

            case AC_VLOUVER_FRONTEND_TOP:
                return AC_LOUVERV_SWING_TOP;

            case AC_VLOUVER_FRONTEND_MIDDLE_ABOVE:
                return AC_LOUVERV_SWING_MIDDLE_ABOVE;

            case AC_VLOUVER_FRONTEND_MIDDLE:
                return AC_LOUVERV_SWING_MIDDLE;

            case AC_VLOUVER_FRONTEND_MIDDLE_BELOW:
                return AC_LOUVERV_SWING_MIDDLE_BELOW;

            case AC_VLOUVER_FRONTEND_BOTTOM:
                return AC_LOUVERV_SWING_BOTTOM;

            default:
                ESP_LOGD(TAG, "vlouverFrontendToAUXvlouver: unknown vertical louver state = %u", vLouver);
                return AC_LOUVERV_OFF;
            }
        }

        bool AirCon::setVLouverSequence(const ac_louver_V vLouver)
        {
            // нет смысла в последовательности, если нет коннекта с кондиционером
            if (!get_has_connection())
            {
                ESP_LOGE(TAG, "setVLouverSequence: no pings from HVAC. It seems like no AC connected.");
                return false;
            }
            if (vLouver == AC_LOUVERV_UNTOUCHED)
                return false; // выходим, чтобы не тратить время

            if ((vLouver > AC_LOUVERV_OFF) || (vLouver == 0x06))
                return false; // нет таких команд

            // формируем команду
            ac_command_t cmd;
            _clearCommand(&cmd); // не забываем очищать, а то будет мусор
            cmd.louver.louver_v = vLouver;
            // добавляем команду в последовательность
            if (!commandSequence(&cmd))
                return false;

            ESP_LOGV(TAG, "setVLouverSequence: loaded (vLouver = %02X)", vLouver);
            return true;
        }

        bool AirCon::setVLouverFrontendSequence(const ac_vlouver_frontend vLouver)
        {
            return setVLouverSequence(vlouverFrontendToAUXvlouver(vLouver));
        }

        void AirCon::set_packet_timeout(uint32_t ms)
        {
            if (ms < Constants::AC_PACKET_TIMEOUT_MIN)
                ms = Constants::AC_PACKET_TIMEOUT_MIN;
            if (ms > Constants::AC_PACKET_TIMEOUT_MAX)
                ms = Constants::AC_PACKET_TIMEOUT_MAX;
            this->_packet_timeout = ms;
        }

        void AirCon::setup()
        {

            // заполнение шаблона параметров отображения виджета
            // GK: всё же похоже правильнее это делать тут, а не в initAC()
            // initAC() в формируемом питоном коде вызывается до вызова aux_ac.set_supported_***() с установленными пользователем в конфиге параметрами
            _traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);

            _traits.set_supported_modes(this->_supported_modes);
            _traits.set_supported_swing_modes(this->_supported_swing_modes);
            _traits.set_supported_presets(this->_supported_presets);
            // ESPHome moved these setters from ClimateTraits to Climate
            // in 2026.x; the traits versions are deprecated and slated for
            // removal in 2026.11.0. Same signature, just a different host.
            this->set_supported_custom_presets(this->_supported_custom_presets);
            this->set_supported_custom_fan_modes(this->_supported_custom_fan_modes);

            // tells the frontend what range of temperatures the climate device should display (gauge min/max values)
            // TODO: GK: а вот здесь похоже неправильно. Похоже, так мы не сможем выставить в конфиге свой диапазон температур - всегда будет от AC_MIN_TEMPERATURE до AC_MAX_TEMPERATURE
            _traits.set_visual_min_temperature(Constants::AC_MIN_TEMPERATURE);
            _traits.set_visual_max_temperature(Constants::AC_MAX_TEMPERATURE);
            // the step with which to increase/decrease target temperature. This also affects with how many decimal places the temperature is shown.
            _traits.set_visual_temperature_step(Constants::AC_TEMPERATURE_STEP);

            /* + MINIMAL SET */
            _traits.add_supported_mode(ClimateMode::CLIMATE_MODE_OFF);
            _traits.add_supported_mode(ClimateMode::CLIMATE_MODE_FAN_ONLY);
            _traits.add_supported_fan_mode(ClimateFanMode::CLIMATE_FAN_AUTO);
            _traits.add_supported_fan_mode(ClimateFanMode::CLIMATE_FAN_LOW);
            _traits.add_supported_fan_mode(ClimateFanMode::CLIMATE_FAN_MEDIUM);
            _traits.add_supported_fan_mode(ClimateFanMode::CLIMATE_FAN_HIGH);
            _traits.add_supported_swing_mode(ClimateSwingMode::CLIMATE_SWING_OFF);
            //_traits.add_supported_swing_mode(ClimateSwingMode::CLIMATE_SWING_VERTICAL);
            //_traits.add_supported_swing_mode(ClimateSwingMode::CLIMATE_SWING_BOTH);
            _traits.add_supported_preset(ClimatePreset::CLIMATE_PRESET_NONE);
            //_traits.add_supported_preset(ClimatePreset::CLIMATE_PRESET_SLEEP);

            // if the climate device supports reporting the active current action of the device with the action property.
            if (this->_show_action)
            {
                _traits.add_feature_flags(climate::CLIMATE_SUPPORTS_ACTION);
            }

            _publish_binary_if_changed(sensor_connection_state_, false);
        }

        void AirCon::loop()
        {
            if (!get_hw_initialized())
                return;


            /// отрабатываем состояния конечного автомата
            switch (_ac_state)
            {
            case ACSM_RECEIVING_PACKET:
                // находимся в процессе получения пакета, никакие отправки в этом состоянии невозможны
                _doReceivingPacketState();
                break;

            case ACSM_PARSING_PACKET:
                // разбираем полученный пакет
                _doParsingPacket();
                break;

            case ACSM_SENDING_PACKET:
                // отправляем пакет сплиту
                _doSendingPacketState();
                break;

            case ACSM_IDLE: // ничего не делаем, ждем, на что бы среагировать
            default:        // если состояние какое-то посторонее, то считаем, что IDLE
                _doIdleState();
                break;
            }

            // проверка потери связи с кондиционером при длительном отсутствии пингов
            if (_has_connection && (millis() - _last_ping_ms > _connection_timeout_ms))
            {
                ESP_LOGW(TAG, "Connection lost: no pings from HVAC for %" PRIu32 " ms.", millis() - _last_ping_ms);
                _has_connection = false;
                _startupSequenceComplete = false;
                _clearSequence();
                _publish_binary_if_changed(sensor_connection_state_, false);
            }

            // раз в заданное количество миллисекунд запрашиваем обновление статуса кондиционера
            if ((millis() - _dataMillis) > _update_period)
            {
                _dataMillis = millis();

                // запрашиваем статус только если очередь команд не занята, чтобы опросы не накапливались
                if (get_has_connection() && !hasSequence())
                    getStatusBigAndSmall();
            }
        }

    } // namespace aux_ac
} // namespace esphome
