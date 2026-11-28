// SPDX-License-Identifier: GPL-3.0-or-later

#ifdef LASERMAN_TS35

#    include <cstdint>

#    include "Alarm.h"
#    include "Channel.h"
#    include "Job.h"
#    include "Limit.h"
#    include "Machine/Homing.h"
#    include "Machine/MachineConfig.h"
#    include "Machine/UserOutputs.h"
#    include "Module.h"
#    include "Pin.h"
#    include "Planner.h"
#    include "Protocol.h"
#    include "Report.h"
#    include "Serial.h"
#    include "Settings.h"
#    include "System.h"

#    include <Arduino.h>
#    include <Preferences.h>
#    include <TFT_eSPI.h>
#    include <WiFi.h>
#    include <array>
#    include <atomic>
#    include <cstdio>
#    include <cstdlib>
#    include <exception>
#    include <optional>
#    include <string_view>
#    include <driver/gpio.h>
#    include <freertos/timers.h>

// The MKS LTS V1.1 buzzer is active high. Arduino calls this after the
// ESP32 samples its boot straps and before FluidNC starts loading its YAML.
extern "C" void initVariant() {
    gpio_set_level(GPIO_NUM_0, 0);
    gpio_set_direction(GPIO_NUM_0, GPIO_MODE_OUTPUT);
}

namespace {
    constexpr int backlightPin = 5;
    constexpr std::array<int, 8> displayPins = {
        TFT_SCLK, TFT_MISO, TFT_MOSI, TFT_CS, TFT_DC, TFT_RST, TOUCH_CS, backlightPin,
    };
    constexpr int screenWidth = 480;
    constexpr int screenHeight = 320;
    constexpr int inset = 32;

    struct Point {
        int x = 0;
        int y = 0;
    };

    constexpr std::array<Point, 5> targets = {{
        { inset, inset },
        { screenWidth - 1 - inset, inset },
        { inset, screenHeight - 1 - inset },
        { screenWidth - 1 - inset, screenHeight - 1 - inset },
        { screenWidth / 2, screenHeight / 2 },
    }};
    using TouchSamples = std::array<Point, targets.size()>;

    struct Calibration {
        // Signed endpoints account for inverted axes. Values are measured at the inset targets.
        int left = 0;
        int right = 0;
        int top = 0;
        int bottom = 0;
        uint32_t swapAxes = 0;

        bool valid() const {
            auto raw = [](int value) { return value >= 0 && value <= 4095; };
            return swapAxes <= 1 && raw(left) && raw(right) && raw(top) && raw(bottom) &&
                   std::abs(right - left) >= 800 && std::abs(bottom - top) >= 800;
        }

        Point toScreen(Point p) const {
            const int rawX = swapAxes ? p.y : p.x;
            const int rawY = swapAxes ? p.x : p.y;
            return {
                inset + (rawX - left) * (screenWidth - 1 - 2 * inset) / (right - left),
                inset + (rawY - top) * (screenHeight - 1 - 2 * inset) / (bottom - top),
            };
        }

        static Calibration fit(const TouchSamples& samples) {
            const auto& tl = samples[0];
            const auto& tr = samples[1];
            const auto& bl = samples[2];
            const auto& br = samples[3];
            const bool swap = std::abs(tr.y + br.y - tl.y - bl.y) > std::abs(tr.x + br.x - tl.x - bl.x);
            auto x = [swap](Point p) { return swap ? p.y : p.x; };
            auto y = [swap](Point p) { return swap ? p.x : p.y; };
            Calibration result {
                (x(tl) + x(bl)) / 2, (x(tr) + x(br)) / 2,
                (y(tl) + y(tr)) / 2, (y(bl) + y(br)) / 2, swap,
            };
            if (!result.valid()) {
                return {};
            }
            for (size_t i = 0; i < targets.size(); ++i) {
                const auto p = result.toScreen(samples[i]);
                if (std::abs(p.x - targets[i].x) > 20 || std::abs(p.y - targets[i].y) > 20) {
                    return {};
                }
            }
            return result;
        }

        bool load() {
            Preferences prefs;
            return prefs.begin("ts35", true) && prefs.getBytes("touch-v1", this, sizeof(*this)) == sizeof(*this) && valid();
        }

        bool save() const {
            Preferences prefs;
            return prefs.begin("ts35") && prefs.putBytes("touch-v1", this, sizeof(*this)) == sizeof(*this);
        }
    };

    bool readTouch(TFT_eSPI& screen, Point& raw, bool tracking = false) {
        // Keep a lighter contact once a press has started.
        const auto minimumPressure = tracking ? 170 : 250;
        if (screen.getTouchRawZ() < minimumPressure) {
            return false;
        }
        uint16_t x, y;
        screen.getTouchRaw(&x, &y);
        raw = { x, y };
        return true;
    }

    // Accept two agreeing samples so a noisy first sample does not spoil a tap.
    // Dispatch once after release. Two displaced samples cancel a drag.
    class Tap {
        static constexpr int releaseSamples = 3;
        static constexpr int settleDistance = 125;
        static constexpr int dragDistance = 180;

        int _released = 0;
        int _displaced = 0;
        bool _armed = false;
        bool _hasSample = false;
        bool _stable = false;
        bool _dragged = false;
        Point _origin;

        static bool close(Point a, Point b, int distance) {
            return std::abs(a.x - b.x) <= distance && std::abs(a.y - b.y) <= distance;
        }

    public:
        bool tracking() const { return _hasSample; }

        bool sample(bool pressed, Point raw, Point& touched) {
            if (pressed) {
                _released = 0;
                if (!_armed || _dragged) {
                    return false;
                }
                if (_stable) {
                    if (close(raw, _origin, dragDistance)) {
                        _displaced = 0;
                    } else if (++_displaced >= 2) {
                        _dragged = true;
                    }
                } else if (_hasSample && close(raw, _origin, settleDistance)) {
                    _origin = { (raw.x + _origin.x) / 2, (raw.y + _origin.y) / 2 };
                    _stable = true;
                } else {
                    _origin = raw;
                    _hasSample = true;
                }
                return false;
            }
            if (_released == releaseSamples || ++_released < releaseSamples) {
                return false;
            }
            const bool valid = _stable && !_dragged;
            touched = _origin;
            _armed = true;
            _hasSample = _stable = _dragged = false;
            _displaced = 0;
            return valid;
        }
    };

    using WifiLabel = std::array<char, 40>;

    WifiLabel wifiLabel() {
        WifiLabel label {};
        const auto mode = WiFi.getMode();
        if (mode == WIFI_OFF) {
            std::snprintf(label.data(), label.size(), "Wi-Fi off");
            return label;
        }

        const bool station = mode == WIFI_STA || mode == WIFI_AP_STA;
        const bool connected = station && WiFi.status() == WL_CONNECTED;
        const bool accessPoint = mode == WIFI_AP || mode == WIFI_AP_STA;
        const IPAddress noAddress(0, 0, 0, 0);
        IPAddress ip = connected ? WiFi.localIP() : noAddress;
        bool showAccessPoint = false;
        if (ip == noAddress && accessPoint) {
            ip = WiFi.softAPIP();
            showAccessPoint = true;
        }
        if (ip == noAddress) {
            std::snprintf(label.data(), label.size(), "%s",
                          connected || accessPoint ? "Wi-Fi: waiting for IP" : "Wi-Fi: disconnected");
        } else {
            std::snprintf(label.data(), label.size(), "%s %u.%u.%u.%u",
                          showAccessPoint ? "Wi-Fi hotspot" : "Wi-Fi connected",
                          unsigned(ip[0]), unsigned(ip[1]), unsigned(ip[2]), unsigned(ip[3]));
        }
        return label;
    }

    enum class Action : uint8_t { XMinus, XPlus, YMinus, YPlus, Home, Fan, Calibrate, JogStep, JogFeed, Center, Aim };

    struct Button {
        Action action;
        int x;
        int y;
        int w;
        const char* label;
        const char* command;
        const char* jogAxis = nullptr;

        bool contains(Point p) const { return p.x >= x && p.x < x + w && p.y >= y && p.y < y + 54; }
    };

    struct JogStep {
        const char* label;
        const char* distance;
    };

    constexpr std::array<JogStep, 4> jogSteps = {{
        { "0.1 mm", "0.1" },
        { "1 mm", "1" },
        { "10 mm", "10" },
        { "100 mm", "100" },
    }};
    constexpr std::array<unsigned, 4> jogFeeds = { 900, 1200, 1800, 2400 };

    struct JogSettings {
        size_t step = 1;
        size_t feed = 2;

        bool valid() const { return step < jogSteps.size() && feed < jogFeeds.size(); }
    };

    constexpr std::array<Button, 11> buttons = {{
        { Action::XMinus, 12, 169, 96, "X-", nullptr, "X-" },
        { Action::XPlus, 216, 169, 96, "X+", nullptr, "X" },
        { Action::YMinus, 114, 233, 96, "Y-", nullptr, "Y-" },
        { Action::YPlus, 114, 105, 96, "Y+", nullptr, "Y" },
        { Action::Home, 12, 105, 96, "Home XY", "$H" },
        { Action::Fan, 326, 169, 142, "Fan on", nullptr },
        { Action::Calibrate, 326, 233, 142, "Touch", nullptr },
        { Action::JogStep, 114, 169, 96, nullptr, nullptr },
        { Action::JogFeed, 216, 233, 96, nullptr, nullptr },
        { Action::Center, 12, 233, 96, "Center", nullptr },
        { Action::Aim, 326, 105, 142, "Aim", nullptr },
    }};

    void formatJogLine(char* line, size_t size, const Button& button, JogSettings jog) {
        std::snprintf(line, size, "$J=G91 G21 %s%s F%u", button.jogAxis, jogSteps[jog.step].distance, jogFeeds[jog.feed]);
    }

    void formatCenterJog(char* line, size_t size, JogSettings jog) {
        const auto center = [](axis_t axis) {
            return (double(limitsMinPosition(axis)) + double(limitsMaxPosition(axis))) * 0.5;
        };
        std::snprintf(line, size, "$J=G90 G21 G53 X%.4f Y%.4f F%u", center(X_AXIS), center(Y_AXIS), jogFeeds[jog.feed]);
    }

    bool unhomedAlarm() {
        return state_is(State::Alarm) && lastAlarm == ExecAlarm::Unhomed;
    }

    using PositionLabel = std::array<char, 38>;

    PositionLabel positionLabel(State state) {
        PositionLabel label {};
        if (state == State::Starting || state == State::Homing || state == State::ConfigAlarm ||
            state == State::Critical || Machine::Homing::unhomed_axes()) {
            std::snprintf(label.data(), label.size(), "Work X: --   Y: -- mm");
            return label;
        }

        // Use local buffers because the protocol task also reads position for status reports.
        steps_t steps[MAX_N_AXIS] {};
        float machine[MAX_N_AXIS] {};
        get_steps(steps);
        steps_to_mpos(machine, steps);
        const auto work = [&machine](axis_t axis) {
            const float offset = gc_state.coord_system[axis] + gc_state.coord_offset[axis] + gc_state.tool_length_offset[axis];
            return double(machine[axis] - offset);
        };
        std::snprintf(label.data(), label.size(), "Work X:%.3f  Y:%.3f mm", work(X_AXIS), work(Y_AXIS));
        return label;
    }

    constexpr SpindleSpeed aimSpeed = 5;

    class PanelChannel final : public Channel {
        struct Request {
            const Button* button;
            JogSettings jog;
            bool aimOff;
            TickType_t submitted;
            uint32_t generation;
        };

        QueueHandle_t _requests = nullptr;
        static PanelChannel* _source;
        Request _dispatch {};
        std::atomic<uint32_t> _generation { 0 };
        std::atomic<Error> _result { Error::NoData };
        std::atomic<bool> _fanOn { false };
        std::atomic<bool> _aimOn { false };

    public:
        PanelChannel() : Channel("TS35") {}

        bool begin() {
            _requests = xQueueCreate(1, sizeof(Request));
            return _requests != nullptr;
        }

        void attach() {
            _source = this;
            static AsyncUserCommand panelAction(nullptr, "TS35/Action", dispatch, anyState);
            allChannels.registration(this);
        }

        void close() {
            vQueueDelete(_requests);
            _requests = nullptr;
        }

        bool submit(const Button& button, JogSettings jog, bool aimOff = false) {
            const Request request { &button, jog, aimOff, xTaskGetTickCount(), _generation.load() };
            return !_pending_ack.load() && xQueueSend(_requests, &request, 0) == pdTRUE;
        }

        bool fanOn() const { return _fanOn.load(); }

        bool aimActive() const {
            return _aimOn.load() && gc_state.modal.spindle == SpindleState::Cw && gc_state.spindle_speed == aimSpeed &&
                   !state_is(State::Alarm) && !state_is(State::Critical) && !state_is(State::ConfigAlarm);
        }

        Error takeResult() { return _result.exchange(Error::NoData); }

        Error pollLine(char* line) override {
            if (_aimOn.load() && !aimActive()) {
                _aimOn.store(false);
            }
            if (!line || _pending_ack.load() || pending_processing_refs() || xQueueReceive(_requests, &_dispatch, 0) != pdTRUE) {
                return Error::NoData;
            }
            _pending_ack.store(true);
            std::snprintf(line, maxLine, "$TS35/Action");
            return Error::Ok;
        }

    private:
        // This command is scheduled by FluidNC on the protocol task. A sender
        // on a different channel cannot invoke the queued panel action.
        static Error dispatch(const char*, AuthenticationLevel auth, Channel& out) {
            if (_source != &out) {
                return Error::AuthenticationFailed;
            }
            if (_source->_dispatch.button->action == Action::Center) {
                protocol_exec_rt_system();
            }
            if (const auto error = _source->validateAction(); error != Error::Ok) {
                return error;
            }
            const auto& request = _source->_dispatch;
            const auto& button = *request.button;
            if (button.action == Action::Aim) {
                return request.aimOff ? _source->turnAimOff(out, auth) : _source->turnAimOn(out, auth);
            }
            if (button.action == Action::Fan) {
                const bool on = !_source->fanOn();
                const auto result = execute_line(on ? "M67 E0 Q87" : "M67 E0 Q0", out, auth, true);
                if (result == Error::Ok && !sys.abort()) {
                    _source->_fanOn.store(on);
                }
                return result;
            }
            if ((button.action == Action::Home || button.action == Action::Center) && _source->aimActive()) {
                if (const auto result = _source->turnAimOff(out, auth); result != Error::Ok) {
                    return result;
                }
                if (sys.abort() || !state_is(State::Idle)) {
                    return Error::SystemGcLock;
                }
            }
            if (button.action == Action::Center) {
                if (const auto result = _source->validateAction(); result != Error::Ok) {
                    return result;
                }
                if (!spindle || spindle->get_state() != SpindleState::Disable || gc_state.modal.spindle != SpindleState::Disable) {
                    return Error::IdleError;
                }
                char line[64];
                formatCenterJog(line, sizeof(line), request.jog);
                return execute_line(line, out, auth, true);
            }
            if (button.jogAxis) {
                char line[32];
                formatJogLine(line, sizeof(line), button, request.jog);
                return execute_line(line, out, auth, true);
            }
            return execute_line(button.command, out, auth, true);
        }

        static bool aimAvailable() {
            if (!spindle || std::string_view(spindle->name()) != "Laser" || !spindle->_off_on_alarm ||
                spindle->_spinup_ms || spindle->_spindown_ms) {
                return false;
            }
            // Keep the aiming output bound to the LaserMan's validated linear PWM map.
            const auto& speeds = spindle->_speeds;
            if (speeds.size() != 2 || speeds[0].speed != 0 || speeds[0].percent != 0 ||
                speeds[1].speed != 1000 || speeds[1].percent != 100) {
                return false;
            }
            for (const auto pin : config->_control->_pins) {
                if (pin->letter() == 'F' && pin->defined()) {
                    return true;
                }
            }
            return false;
        }

        Error turnAimOff(Channel& out, AuthenticationLevel auth) {
            const auto result = execute_line("M5", out, auth, true);
            if (result == Error::Ok) {
                _aimOn.store(false);
            }
            return result;
        }

        Error turnAimOn(Channel& out, AuthenticationLevel auth) {
            protocol_exec_rt_system();
            if (const auto error = validateAction(); error != Error::Ok) {
                return error;
            }
            if (spindle->get_state() != SpindleState::Disable || sys.spindle_speed_ovr() != 100) {
                return Error::IdleError;
            }
            const auto result = execute_line("M3 S5 G1 F1000", out, auth, true);
            if (result == Error::Ok && !sys.abort() && state_is(State::Idle)) {
                _aimOn.store(true);
                return Error::Ok;
            }
            return result == Error::Ok ? Error::SystemGcLock : result;
        }

        Error validateAction() {
            if (!_pending_ack.load() || _dispatch.generation != _generation.load()) {
                return Error::Reset;
            }
            if (xTaskGetTickCount() - _dispatch.submitted > pdMS_TO_TICKS(350)) {
                return Error::AnotherInterfaceBusy;
            }
            if (sys.abort() || Job::active() || plan_get_current_block()) {
                return Error::AnotherInterfaceBusy;
            }
            const auto action = _dispatch.button->action;
            if (!state_is(State::Idle) && !(action == Action::Home && unhomedAlarm())) {
                return Error::SystemGcLock;
            }
            if (config->_control->pins_block_unlock() || config->_control->safety_door_ajar()) {
                return Error::CheckStartupPins;
            }
            if (gc_state.modal.spindle != SpindleState::Disable && !aimActive()) {
                return Error::IdleError;
            }
            switch (action) {
                case Action::Home:
                    return Error::Ok;
                case Action::Center:
                    if (Machine::Homing::unhomed_axes() || sys.suspend().value) {
                        return Error::SystemGcLock;
                    }
                    if (!_dispatch.jog.valid()) {
                        return Error::InvalidStatement;
                    }
                    return config->_axes->_axis[X_AXIS]->_softLimits && config->_axes->_axis[Y_AXIS]->_softLimits ?
                               Error::Ok : Error::SoftLimitError;
                case Action::Aim:
                    if (_dispatch.aimOff) {
                        return aimActive() ? Error::Ok : Error::SystemGcLock;
                    }
                    if (!aimAvailable()) {
                        return Error::SettingDisabledLaser;
                    }
                    return Machine::Homing::unhomed_axes() || sys.suspend().value ? Error::SystemGcLock : Error::Ok;
                case Action::Fan:
                    return config->_userOutputs->_analogOutput[0].defined() ? Error::Ok : Error::SettingDisabled;
                default:
                    if (!_dispatch.button->jogAxis || !_dispatch.jog.valid()) {
                        return Error::InvalidStatement;
                    }
                    if (Machine::Homing::unhomed_axes()) {
                        return Error::SystemGcLock;
                    }
                    const auto axis = action == Action::XMinus || action == Action::XPlus ? X_AXIS : Y_AXIS;
                    return config->_axes->_axis[axis]->_softLimits ? Error::Ok : Error::SoftLimitError;
            }
        }

    public:
        void ack(Error status) override {
            _result.store(status);
            clear_pending_ack();
        }

        void flushRx() override {
            _fanOn.store(false);
            _aimOn.store(false);
            ++_generation;
            xQueueReset(_requests);
            Channel::flushRx();
            _result.store(Error::Reset);
        }

        size_t write(uint8_t) override { return 1; }
    };

    PanelChannel* PanelChannel::_source = nullptr;

    class LaserManAlarm final : public ConfigurableModule {
        Pin _buzzer;
        bool _sounding = false;

        static void update(TimerHandle_t timer) {
            auto& alarm = *static_cast<LaserManAlarm*>(pvTimerGetTimerID(timer));
            const bool sounding = state_is(State::Critical) && lastAlarm == ExecAlarm::HardStop;
            if (sounding != alarm._sounding) {
                alarm._buzzer.write(sounding);
                alarm._sounding = sounding;
            }
        }

    public:
        explicit LaserManAlarm(const char* name) : ConfigurableModule(name) {}

        void group(Configuration::HandlerBase& handler) override {
            handler.item("buzzer_pin", _buzzer);
        }

        void init() override {
            if (!_buzzer.defined() || state_is(State::ConfigAlarm)) {
                return;
            }
            _buzzer.setAttr(Pin::Attr::Output);
            _buzzer.off();

            // A timer keeps the indication independent of the display and of
            // the motion protocol loop, which can wait in a suspended state.
            const auto timer = xTimerCreate("laserman_alarm", pdMS_TO_TICKS(50), pdTRUE, this, update);
            if (!timer) {
                log_error("LaserMan alarm: could not create buzzer timer");
                return;
            }
            if (xTimerStart(timer, portMAX_DELAY) != pdPASS) {
                xTimerDelete(timer, portMAX_DELAY);
                log_error("LaserMan alarm: could not start buzzer timer");
                return;
            }
            log_info("LaserMan alarm buzzer on " << _buzzer.name());
        }
    };

    ConfigurableModuleFactory::InstanceBuilder<LaserManAlarm> laserManAlarmModule("laserman_alarm");

    class TS35 final : public ConfigurableModule {
    public:
        explicit TS35(const char* name) : ConfigurableModule(name) {}

        void group(Configuration::HandlerBase& handler) override {
            handler.item("enabled", _enabled);
            handler.item("controls", _controls);
            handler.item("backlight_active_low", _backlightActiveLow);
        }

        void init() override {
            if (!_enabled || state_is(State::ConfigAlarm)) {
                return;
            }
            if (_started || config->_board != "MKS LTS V1.1") {
                log_error("TS35: requires a single panel on MKS LTS V1.1");
                return;
            }
            // The SD fallback bus takes the display's GPIOs without claiming them.
            if (config->_spi && config->_spi->defined() && !config->_spi->_sck.defined()) {
                log_error("TS35: default SPI bus already uses the display GPIOs");
                return;
            }
            try {
                for (size_t i = 0; i < displayPins.size(); ++i) {
                    _pins[i] = Pin::create("gpio." + std::to_string(displayPins[i]));
                }
            } catch (const std::exception&) {
                releasePins();
                log_error("TS35: display GPIOs unavailable");
                return;
            }

            if (_controls && !_channel.begin()) {
                _controls = false;
                log_error("TS35: command queue unavailable");
            }
            if (xTaskCreatePinnedToCore(run, "ts35", 4096, this, tskIDLE_PRIORITY + 1, nullptr, SUPPORT_TASK_CORE) != pdPASS) {
                if (_controls) {
                    _channel.close();
                }
                releasePins();
                log_error("TS35: could not start display task");
                return;
            }
            if (_controls) {
                _channel.attach();
            }
            _started = true;
            log_info("TS35: " << (_controls ? "touch controls enabled" : "read-only display"));
        }

    private:
        static bool _started;
        bool _enabled = false;
        bool _controls = false;
        bool _backlightActiveLow = true;
        std::array<Pin, displayPins.size()> _pins;
        PanelChannel _channel;
        WifiLabel _wifiText {};
        TickType_t _lastWifiCheck = 0;
        PositionLabel _positionText {};
        TickType_t _lastPositionCheck = 0;

        void releasePins() {
            for (auto& pin : _pins) {
                pin = Pin();
            }
        }

        static void run(void* arg) {
            static_cast<TS35*>(arg)->displayLoop();
        }

        static void text(TFT_eSPI& screen, int y, const char* label) {
            screen.setTextDatum(TL_DATUM);
            screen.setTextColor(TFT_WHITE, TFT_BLACK);
            screen.fillRect(12, y, screenWidth - 24, 20, TFT_BLACK);
            screen.drawString(label, 12, y);
        }

        void updateWifi(TFT_eSPI& screen, TickType_t now, bool redraw = false) {
            if (!redraw && _wifiText[0] && now - _lastWifiCheck < pdMS_TO_TICKS(500)) {
                return;
            }
            _lastWifiCheck = now;
            const auto label = wifiLabel();
            if (redraw || label != _wifiText) {
                _wifiText = label;
                text(screen, 56, _wifiText.data());
            }
        }

        void updatePosition(TFT_eSPI& screen, TickType_t now, bool redraw = false) {
            if (!redraw && _positionText[0] && now - _lastPositionCheck < pdMS_TO_TICKS(125)) {
                return;
            }
            _lastPositionCheck = now;
            const auto label = positionLabel(sys.state());
            if (redraw || label != _positionText) {
                _positionText = label;
                text(screen, 78, _positionText.data());
            }
        }

        static void drawButton(TFT_eSPI& screen, const Button& button, JogSettings jog, bool active = false) {
            const bool stepSelector = button.action == Action::JogStep;
            const bool feedSelector = button.action == Action::JogFeed;
            const auto background = active ? TFT_MAROON : (stepSelector || feedSelector ? TFT_BLUE : TFT_DARKGREY);
            char feedLabel[12];
            const char* label = active ? (button.action == Action::Fan ? "Fan off" : "Aim off") :
                                       (stepSelector ? jogSteps[jog.step].label : button.label);
            if (feedSelector) {
                std::snprintf(feedLabel, sizeof(feedLabel), "F %u", jogFeeds[jog.feed]);
                label = feedLabel;
            }
            screen.setTextDatum(MC_DATUM);
            screen.fillRoundRect(button.x, button.y, button.w, 54, 7, background);
            screen.setTextColor(TFT_WHITE, background);
            screen.drawString(label, button.x + button.w / 2, button.y + 27);
        }

        static void drawControls(TFT_eSPI& screen, JogSettings jog) {
            screen.fillScreen(TFT_BLACK);
            text(screen, 12, "Flying Bear LaserMan / FluidNC");
            screen.drawFastHLine(12, 99, screenWidth - 24, TFT_DARKGREY);
            screen.drawFastHLine(12, 289, screenWidth - 24, TFT_DARKGREY);
            for (const auto& button : buttons) {
                drawButton(screen, button, jog);
            }
        }

        static void drawCalibration(TFT_eSPI& screen, size_t index, bool retry = false) {
            screen.fillScreen(TFT_BLACK);
            const auto target = targets[index];
            screen.drawCircle(target.x, target.y, 12, TFT_CYAN);
            screen.drawFastHLine(target.x - 17, target.y, 35, TFT_CYAN);
            screen.drawFastVLine(target.x, target.y - 17, 35, TFT_CYAN);
            text(screen, 96, retry ? "Please calibrate again." : "Touch calibration");
            char hint[44];
            snprintf(hint, sizeof(hint), "Tap crosshair %u/5", unsigned(index + 1));
            text(screen, 117, hint);
        }

        static const char* resultText(Error result) {
            switch (result) {
                case Error::Ok:                   return "Command accepted";
                case Error::AnotherInterfaceBusy: return "Controller busy";
                case Error::SystemGcLock:         return "Motion locked / home first";
                case Error::CheckStartupPins:     return "Safety input active";
                case Error::IdleError:            return "Turn laser off first (M5)";
                case Error::SoftLimitError:       return "Jogging requires soft limits";
                case Error::SettingDisabledLaser: return "Aim: check laser profile";
                case Error::Reset:                return "Controller reset";
                default:                          return errorString(result);
            }
        }

        void showReadOnly(TFT_eSPI& screen) {
            text(screen, 12, "Flying Bear LaserMan / FluidNC");
            State lastState = State::Starting;
            bool first = true;
            for (;;) {
                const auto state = sys.state();
                if (first || state != lastState) {
                    text(screen, 34, state == State::Held ? "Hold" : state_name());
                    lastState = state;
                    first = false;
                }
                Point raw;
                char label[32] = "Touch test";
                if (readTouch(screen, raw)) {
                    snprintf(label, sizeof(label), "Raw X:%d Y:%d", raw.x, raw.y);
                }
                text(screen, 106, label);
                const auto now = xTaskGetTickCount();
                updateWifi(screen, now);
                updatePosition(screen, now);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }

        void displayLoop() {
            pinMode(backlightPin, OUTPUT);
            digitalWrite(backlightPin, _backlightActiveLow ? HIGH : LOW);

            // The TFT library uses VSPI; FluidNC's ESP32 SD driver uses HSPI.
            TFT_eSPI screen;
            screen.init();
            screen.setRotation(1);
            screen.fillScreen(TFT_BLACK);
            screen.setTextFont(1);
            screen.setTextSize(2);
            digitalWrite(backlightPin, _backlightActiveLow ? LOW : HIGH);

            if (!_controls) {
                showReadOnly(screen);
                return;
            }

            Calibration calibration;
            TouchSamples samples;
            bool calibrating = !calibration.load();
            size_t target = 0;
            JogSettings jog;
            if (calibrating) {
                drawCalibration(screen, target);
            } else {
                drawControls(screen, jog);
            }

            Tap tap;
            State lastState = State::Starting;
            bool redrawState = true;
            std::optional<Action> confirmation;
            bool lastAimActive = false;
            bool lastFanOn = false;
            TickType_t confirmSince = 0;
            for (;;) {
                const auto now = xTaskGetTickCount();
                if (!calibrating) {
                    updateWifi(screen, now, redrawState);
                    updatePosition(screen, now, redrawState);
                    const bool fanOn = _channel.fanOn();
                    if (redrawState || fanOn != lastFanOn) {
                        drawButton(screen, buttons[static_cast<size_t>(Action::Fan)], jog, fanOn);
                        lastFanOn = fanOn;
                    }
                    const bool aimActive = _channel.aimActive();
                    if (redrawState || aimActive != lastAimActive) {
                        drawButton(screen, buttons.back(), jog, aimActive);
                        if (aimActive != lastAimActive) {
                            text(screen, 292, aimActive ? "Aim mode on" : "Aim mode off");
                        }
                        lastAimActive = aimActive;
                    }
                }
                const auto state = sys.state();
                if (!calibrating && (redrawState || state != lastState)) {
                    const bool homeRequired = unhomedAlarm();
                    text(screen, 34, homeRequired ? "Homing required" : (state == State::Held ? "Hold" : state_name()));
                    lastState = state;
                    redrawState = false;
                }
                if (const auto result = _channel.takeResult(); result != Error::NoData && !calibrating) {
                    if (result == Error::Reset) {
                        confirmation.reset();
                    }
                    text(screen, 292, resultText(result));
                }

                if (confirmation && (now - confirmSince > pdMS_TO_TICKS(3000) ||
                    (!state_is(State::Idle) && !(*confirmation == Action::Home && unhomedAlarm())))) {
                    confirmation.reset();
                    text(screen, 292, "");
                }

                Point raw, touched;
                const bool pressed = readTouch(screen, raw, tap.tracking());
                if (tap.sample(pressed, raw, touched)) {
                    if (calibrating) {
                        samples[target++] = touched;
                        if (target != targets.size()) {
                            drawCalibration(screen, target);
                        } else {
                            const auto fitted = Calibration::fit(samples);
                            target = 0;
                            if (fitted.valid()) {
                                calibration = fitted;
                                calibrating = false;
                                redrawState = true;
                                drawControls(screen, jog);
                                const bool saved = (state_is(State::Idle) || unhomedAlarm()) && !Job::active() && calibration.save();
                                text(screen, 292, saved ? "Calibration saved" : "Calibration valid until restart");
                            } else {
                                drawCalibration(screen, target, true);
                            }
                        }
                    } else {
                        const Point position = calibration.toScreen(touched);
                        for (const auto& button : buttons) {
                            if (!button.contains(position)) {
                                continue;
                            }
                            const bool needsConfirmation = button.action == Action::Home || button.action == Action::Aim || button.action == Action::Center;
                            const bool confirmed = confirmation && *confirmation == button.action;
                            confirmation.reset();
                            if (button.action == Action::Aim && _channel.aimActive()) {
                                if (!state_is(State::Idle)) {
                                    text(screen, 292, "Wait until motion stops");
                                } else if (!_channel.submit(button, jog, true)) {
                                    text(screen, 292, "Controller busy");
                                }
                            } else if (button.action == Action::JogStep) {
                                jog.step = (jog.step + 1) % jogSteps.size();
                                drawButton(screen, button, jog);
                                text(screen, 292, "");
                            } else if (button.action == Action::JogFeed) {
                                jog.feed = (jog.feed + 1) % jogFeeds.size();
                                drawButton(screen, button, jog);
                                char label[32];
                                std::snprintf(label, sizeof(label), "Jog speed %u mm/min", jogFeeds[jog.feed]);
                                text(screen, 292, label);
                            } else if (button.action == Action::Calibrate) {
                                if (_channel.aimActive()) {
                                    text(screen, 292, "Turn aim mode off first");
                                    break;
                                }
                                calibrating = true;
                                target = 0;
                                drawCalibration(screen, target);
                            } else if (!state_is(State::Idle) && !(button.action == Action::Home && unhomedAlarm())) {
                                text(screen, 292, "Controls locked");
                            } else if (needsConfirmation && !confirmed) {
                                confirmation = button.action;
                                confirmSince = now;
                                char label[36];
                                std::snprintf(label, sizeof(label), "Tap %s again", button.label);
                                text(screen, 292, label);
                            } else {
                                text(screen, 292, _channel.submit(button, jog) ? "Command sent ..." : "Controller busy");
                            }
                            break;
                        }
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(8));
            }
        }
    };

    bool TS35::_started = false;
    ConfigurableModuleFactory::InstanceBuilder<TS35> ts35Module("ts35");
}

#endif
