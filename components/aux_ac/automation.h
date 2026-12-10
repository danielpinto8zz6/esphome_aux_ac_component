#pragma once

#include "aux_ac.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"

namespace esphome
{
    namespace aux_ac
    {

        // **************************************** DISPLAY ACTIONS ****************************************
        template <typename... Ts>
        class AirConDisplayOffAction : public Action<Ts...>
        {
        public:
            explicit AirConDisplayOffAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                this->ac_->displayOffSequence();
            }

        protected:
            AirCon *ac_;
        };

        template <typename... Ts>
        class AirConDisplayOnAction : public Action<Ts...>
        {
        public:
            explicit AirConDisplayOnAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                this->ac_->displayOnSequence();
            }

        protected:
            AirCon *ac_;
        };

        // **************************************** VERTICAL LOUVER ACTIONS ****************************************
        template <ac_louver_V Position, typename... Ts>
        class AirConVLouverPositionAction : public Action<Ts...>
        {
        public:
            explicit AirConVLouverPositionAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                this->ac_->setVLouverSequence(Position);
            }

        protected:
            AirCon *ac_;
        };

        template <typename... Ts>
        using AirConVLouverSwingAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_UPDOWN, Ts...>;
        template <typename... Ts>
        using AirConVLouverStopAction = AirConVLouverPositionAction<AC_LOUVERV_OFF, Ts...>;
        template <typename... Ts>
        using AirConVLouverTopAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_TOP, Ts...>;
        template <typename... Ts>
        using AirConVLouverMiddleAboveAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_MIDDLE_ABOVE, Ts...>;
        template <typename... Ts>
        using AirConVLouverMiddleAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_MIDDLE, Ts...>;
        template <typename... Ts>
        using AirConVLouverMiddleBelowAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_MIDDLE_BELOW, Ts...>;
        template <typename... Ts>
        using AirConVLouverBottomAction = AirConVLouverPositionAction<AC_LOUVERV_SWING_BOTTOM, Ts...>;

        template <typename... Ts>
        class AirConVLouverSetAction : public Action<Ts...>
        {
        public:
            TEMPLATABLE_VALUE(uint8_t, value)

            explicit AirConVLouverSetAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                uint8_t vlpos = this->value_.value(x...);
                this->ac_->setVLouverFrontendSequence(static_cast<ac_vlouver_frontend>(vlpos));
            }

        protected:
            AirCon *ac_;
        };

        // **************************************** SEND TEST PACKET ACTION ****************************************
        template <typename... Ts>
        class AirConSendTestPacketAction : public Action<Ts...>
        {
        public:
            explicit AirConSendTestPacketAction(AirCon *ac) : ac_(ac) {}
            void set_data_template(std::function<std::vector<uint8_t>(Ts...)> func)
            {
                this->data_func_ = std::move(func);
                this->static_ = false;
            }
            void set_data_static(const std::vector<uint8_t> &data)
            {
                this->data_static_ = data;
                this->static_ = true;
            }

            void play(const Ts &...x) override
            {
                if (this->static_)
                {
                    this->ac_->sendTestPacket(this->data_static_);
                }
                else
                {
                    auto val = this->data_func_(x...);
                    this->ac_->sendTestPacket(val);
                }
            }

        protected:
            AirCon *ac_;
            bool static_{false};
            std::function<std::vector<uint8_t>(Ts...)> data_func_{};
            std::vector<uint8_t> data_static_{};
        };

        // **************************************** POWER LIMITATION ACTIONS ****************************************
        template <typename... Ts>
        class AirConPowerLimitationOffAction : public Action<Ts...>
        {
        public:
            explicit AirConPowerLimitationOffAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                this->ac_->powerLimitationOffSequence();
            }

        protected:
            AirCon *ac_;
        };

        template <typename... Ts>
        class AirConPowerLimitationOnAction : public Action<Ts...>
        {
        public:
            TEMPLATABLE_VALUE(uint8_t, value)

            explicit AirConPowerLimitationOnAction(AirCon *ac) : ac_(ac) {}

            void play(const Ts &...x) override
            {
                uint8_t pwr_lim = this->value_.value(x...);
                this->ac_->powerLimitationOnSequence(pwr_lim);
            }

        protected:
            AirCon *ac_;
        };

    } // namespace aux_ac
} // namespace esphome
