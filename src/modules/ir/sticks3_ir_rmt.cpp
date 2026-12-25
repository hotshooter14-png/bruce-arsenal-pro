#include "sticks3_ir_rmt.h"

#if defined(BRUCE_STICKS3_RMT_IR)

#include <algorithm>
#include <cstdlib>
#include <vector>

#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"

namespace {
constexpr size_t kRxBufferSymbols = 128;
constexpr size_t kMaxCaptureSymbols = 2048;
constexpr uint32_t kRmtResolutionHz = 1000000;  // 1 tick = 1 microsecond
constexpr uint32_t kMinPulseNs = 50000;         // Reject sub-50us noise glitches
constexpr uint32_t kMaxIdleNs = 20000000;       // 20ms end-of-frame gap
constexpr uint16_t kMaxSymbolDuration = 32767;  // RMT duration field is 15 bits

rmt_channel_handle_t s_rx_channel = nullptr;
rmt_symbol_word_t s_rx_buffer[kRxBufferSymbols];
rmt_symbol_word_t s_rx_capture[kMaxCaptureSymbols];
volatile bool s_rx_overflow = false;
volatile bool s_rx_done = false;
volatile bool s_rx_active = false;
volatile size_t s_rx_symbol_count = 0;

bool sticks3IrRmtRxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t *event, void *) {
    const size_t offset = s_rx_symbol_count;
    const size_t available = (offset < kMaxCaptureSymbols) ? (kMaxCaptureSymbols - offset) : 0;
    const size_t copy_count = (event->num_symbols < available) ? event->num_symbols : available;

    // Partial receive callbacks run in interrupt context. Copy their data into
    // our persistent capture buffer before the RMT driver reuses its buffer.
    for (size_t i = 0; i < copy_count; ++i) {
        s_rx_capture[offset + i] = event->received_symbols[i];
    }
    s_rx_symbol_count = offset + copy_count;
    if (copy_count < event->num_symbols) s_rx_overflow = true;

    if (event->flags.is_last) {
        s_rx_done = true;
        s_rx_active = false;
    }
    return false;
}

bool armReceiver() {
    if (s_rx_channel == nullptr) return false;
    if (s_rx_active) return true;

    s_rx_done = false;
    s_rx_overflow = false;
    s_rx_symbol_count = 0;

    rmt_receive_config_t receive_config = {};
    receive_config.signal_range_min_ns = kMinPulseNs;
    receive_config.signal_range_max_ns = kMaxIdleNs;
    receive_config.flags.en_partial_rx = 1;

    const esp_err_t err = rmt_receive(
        s_rx_channel,
        s_rx_buffer,
        sizeof(s_rx_buffer),
        &receive_config
    );
    if (err != ESP_OK) {
        Serial.printf("[StickS3 IR] rmt_receive failed: %s\n", esp_err_to_name(err));
        return false;
    }

    s_rx_active = true;
    return true;
}

struct PulseSegment {
    uint32_t duration;
    uint8_t level;
};

bool appendRxDuration(
    String &output,
    uint32_t duration,
    bool is_mark,
    bool &started,
    bool &last_was_mark,
    uint32_t &accumulated,
    uint64_t &total_duration,
    uint64_t &total_mark_duration,
    size_t &pulse_count
) {
    if (duration == 0) return true;
    total_duration += duration;

    if (!started) {
        // The demodulating receiver idles HIGH. Ignore the leading idle space
        // and make the first stored value an IR mark.
        if (!is_mark) return true;
        started = true;
        last_was_mark = true;
        accumulated = duration;
        total_mark_duration += duration;
        return true;
    }

    if (is_mark == last_was_mark) {
        accumulated += duration;
        if (is_mark) total_mark_duration += duration;
        return true;
    }

    if (output.length() > 0) output += ' ';
    output += String(accumulated);
    pulse_count++;
    accumulated = duration;
    last_was_mark = is_mark;
    if (is_mark) total_mark_duration += duration;
    return true;
}

bool buildRawData(size_t symbol_count, String &raw_data) {
    if (symbol_count == 0 || symbol_count > kMaxCaptureSymbols || s_rx_overflow) return false;

    raw_data = "";
    raw_data.reserve(symbol_count * 8);

    bool started = false;
    bool last_was_mark = false;
    uint32_t accumulated = 0;
    uint64_t total_duration = 0;
    uint64_t total_mark_duration = 0;
    size_t pulse_count = 0;

    for (size_t i = 0; i < symbol_count; ++i) {
        const rmt_symbol_word_t &symbol = s_rx_capture[i];

        // The StickS3 demodulating receiver is active LOW: LOW = mark,
        // HIGH = space. Convert it to the positive alternating durations
        // expected by Bruce's existing RAW IR file format.
        appendRxDuration(
            raw_data, symbol.duration0, symbol.level0 == 0,
            started, last_was_mark, accumulated,
            total_duration, total_mark_duration, pulse_count
        );
        appendRxDuration(
            raw_data, symbol.duration1, symbol.level1 == 0,
            started, last_was_mark, accumulated,
            total_duration, total_mark_duration, pulse_count
        );
    }

    if (started && accumulated > 0) {
        if (raw_data.length() > 0) raw_data += ' ';
        raw_data += String(accumulated);
        pulse_count++;
    }

    // Ignore empty RMT timeouts and tiny disturbances rather than displaying
    // them as successfully captured remote-control signals.
    return pulse_count >= 3 && total_mark_duration >= 500 && total_duration >= 2000;
}

bool parseRawDurations(const String &raw_data, std::vector<uint32_t> &durations) {
    const char *cursor = raw_data.c_str();
    while (*cursor != '\0') {
        while (*cursor == ' ' || *cursor == '\t' || *cursor == '\r' || *cursor == '\n') cursor++;
        if (*cursor == '\0') break;

        char *end = nullptr;
        const unsigned long value = strtoul(cursor, &end, 10);
        if (end == cursor || value == 0 || value > 600000UL) return false;
        durations.push_back(static_cast<uint32_t>(value));
        cursor = end;
    }
    return durations.size() >= 2;
}

bool makeTxSymbols(const std::vector<uint32_t> &durations, std::vector<rmt_symbol_word_t> &symbols) {
    std::vector<PulseSegment> segments;
    segments.reserve(durations.size() + 4);

    for (size_t i = 0; i < durations.size(); ++i) {
        uint32_t remaining = durations[i];
        const uint8_t level = (i % 2 == 0) ? 1 : 0;  // IR mark is carrier HIGH
        while (remaining > 0) {
            const uint32_t chunk = std::min<uint32_t>(remaining, kMaxSymbolDuration);
            segments.push_back({chunk, level});
            remaining -= chunk;
        }
    }

    symbols.clear();
    symbols.reserve((segments.size() + 1) / 2);
    for (size_t i = 0; i < segments.size(); i += 2) {
        rmt_symbol_word_t symbol = {};
        symbol.duration0 = segments[i].duration;
        symbol.level0 = segments[i].level;
        if (i + 1 < segments.size()) {
            symbol.duration1 = segments[i + 1].duration;
            symbol.level1 = segments[i + 1].level;
        } else {
            // Finish at the inactive (LOW) level.
            symbol.duration1 = 1;
            symbol.level1 = 0;
        }
        symbols.push_back(symbol);
    }
    return !symbols.empty();
}
}  // namespace

bool sticks3IrRmtInit(int rx_pin) {
    if (s_rx_channel != nullptr) return true;
    if (rx_pin < 0) return false;

    rmt_rx_channel_config_t rx_config = {};
    rx_config.gpio_num = static_cast<gpio_num_t>(rx_pin);
    rx_config.clk_src = RMT_CLK_SRC_DEFAULT;
    rx_config.resolution_hz = kRmtResolutionHz;
    rx_config.mem_block_symbols = 48;  // ESP32-S3 RMT RAM: 48 symbols per hardware channel

    esp_err_t err = rmt_new_rx_channel(&rx_config, &s_rx_channel);
    if (err != ESP_OK) {
        Serial.printf("[StickS3 IR] RMT RX channel create failed: %s\n", esp_err_to_name(err));
        s_rx_channel = nullptr;
        return false;
    }

    rmt_rx_event_callbacks_t callbacks = {};
    callbacks.on_recv_done = sticks3IrRmtRxDone;
    err = rmt_rx_register_event_callbacks(s_rx_channel, &callbacks, nullptr);
    if (err != ESP_OK) {
        Serial.printf("[StickS3 IR] RMT RX callback setup failed: %s\n", esp_err_to_name(err));
        rmt_del_channel(s_rx_channel);
        s_rx_channel = nullptr;
        return false;
    }

    err = rmt_enable(s_rx_channel);
    if (err != ESP_OK) {
        Serial.printf("[StickS3 IR] RMT RX enable failed: %s\n", esp_err_to_name(err));
        rmt_del_channel(s_rx_channel);
        s_rx_channel = nullptr;
        return false;
    }

    s_rx_done = false;
    s_rx_active = false;
    s_rx_overflow = false;
    s_rx_symbol_count = 0;
    Serial.printf("[StickS3 IR] RMT RX ready on GPIO%d\n", rx_pin);
    return true;
}

bool sticks3IrRmtStart() {
    return armReceiver();
}

bool sticks3IrRmtPowerHold() {
    return s_rx_channel != nullptr;
}

void sticks3IrRmtStop() {
    if (s_rx_channel != nullptr) {
        // Disabling terminates any pending receive transaction before release.
        rmt_disable(s_rx_channel);
        rmt_del_channel(s_rx_channel);
        s_rx_channel = nullptr;
    }
    s_rx_done = false;
    s_rx_active = false;
    s_rx_overflow = false;
    s_rx_symbol_count = 0;
}

bool sticks3IrRmtReadRaw(String &raw_data) {
    if (!s_rx_done) return false;

    const size_t symbol_count = s_rx_symbol_count;
    s_rx_done = false;
    s_rx_symbol_count = 0;
    s_rx_active = false;

    if (!buildRawData(symbol_count, raw_data)) {
        raw_data = "";
        armReceiver();
        return false;
    }

    Serial.printf("[StickS3 IR] Captured %u RMT symbols\n", static_cast<unsigned>(symbol_count));
    return true;
}

bool sticks3IrRmtTransmitRaw(int tx_pin, uint16_t carrier_hz, const String &raw_data, uint8_t repeats) {
    if (tx_pin < 0 || raw_data.length() == 0) return false;
    if (carrier_hz < 20000 || carrier_hz > 60000) carrier_hz = 38000;

    std::vector<uint32_t> durations;
    durations.reserve(raw_data.length() / 3 + 1);
    if (!parseRawDurations(raw_data, durations)) {
        Serial.println("[StickS3 IR] Invalid RAW duration data");
        return false;
    }

    std::vector<rmt_symbol_word_t> symbols;
    if (!makeTxSymbols(durations, symbols)) return false;

    rmt_channel_handle_t tx_channel = nullptr;
    rmt_encoder_handle_t copy_encoder = nullptr;

    rmt_tx_channel_config_t tx_config = {};
    tx_config.gpio_num = static_cast<gpio_num_t>(tx_pin);
    tx_config.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_config.resolution_hz = kRmtResolutionHz;
    tx_config.mem_block_symbols = 48;  // ESP32-S3 RMT RAM: 48 symbols per hardware channel
    tx_config.trans_queue_depth = 4;

    esp_err_t err = rmt_new_tx_channel(&tx_config, &tx_channel);
    if (err != ESP_OK) {
        Serial.printf("[StickS3 IR] RMT TX channel create failed: %s\n", esp_err_to_name(err));
        return false;
    }

    rmt_carrier_config_t carrier_config = {};
    carrier_config.frequency_hz = carrier_hz;
    carrier_config.duty_cycle = 0.33f;

    err = rmt_apply_carrier(tx_channel, &carrier_config);
    if (err == ESP_OK) {
        rmt_copy_encoder_config_t encoder_config = {};
        err = rmt_new_copy_encoder(&encoder_config, &copy_encoder);
    }
    if (err == ESP_OK) err = rmt_enable(tx_channel);

    bool sent = err == ESP_OK;
    if (!sent) {
        Serial.printf("[StickS3 IR] RMT TX setup failed: %s\n", esp_err_to_name(err));
    } else {
        rmt_transmit_config_t transmit_config = {};
        transmit_config.loop_count = 0;

        for (uint16_t attempt = 0; attempt <= repeats; ++attempt) {
            err = rmt_transmit(
                tx_channel,
                copy_encoder,
                symbols.data(),
                symbols.size() * sizeof(rmt_symbol_word_t),
                &transmit_config
            );
            if (err == ESP_OK) err = rmt_tx_wait_all_done(tx_channel, 5000);
            if (err != ESP_OK) {
                Serial.printf("[StickS3 IR] RMT TX failed: %s\n", esp_err_to_name(err));
                sent = false;
                break;
            }
        }
    }

    if (tx_channel != nullptr) {
        rmt_disable(tx_channel);
        rmt_del_channel(tx_channel);
    }
    if (copy_encoder != nullptr) rmt_del_encoder(copy_encoder);
    return sent;
}

#endif  // BRUCE_STICKS3_RMT_IR
