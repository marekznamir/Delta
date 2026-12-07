#pragma once

#include <cstdint>
#include <utility>
#include <tuple>
#include <functional>

#include "Cords.hpp"

namespace Delta {

constexpr int64_t SF_GATE_RADIUS_MM = 12000;
constexpr int64_t SF_GATE_RADIUS_SQ = SF_GATE_RADIUS_MM * SF_GATE_RADIUS_MM;

using SessionState = uint8_t;
constexpr uint8_t NORMAL = 0x00;
constexpr uint8_t LEARNING = 0x01;
constexpr uint8_t FIRST_POS = 0x02;

using ScreenId = uint8_t;

constexpr uint8_t MAIN_SCREEN = 0x00;
constexpr uint8_t TERMINAL_SCREEN = 0x01;
constexpr uint8_t SETTINGS_SCREEN = 0x02;
constexpr uint8_t LEARNING_SCREEN = 0x03;

struct TrackData {
    int64_t lat0;
    int64_t lon0;
    int64_t sf_dir_x;
    int64_t sf_dir_y;
    int32_t sf_x; // from Point
    int32_t sf_y; // from Point
    int32_t sf_head_mot; // from Point
    uint32_t fastest_lap;
};

class TrackSession {
private:
    SessionState session_state;

    int64_t lat0;
    int64_t lon0;

    int64_t cos_lat0; // * 10^6

    Cords ref_lap;
    Cords curr_lap;

    Point sf_point;
    int64_t sf_dir_x = 0;
    int64_t sf_dir_y = 0;
    int32_t map_mid_x;
    int32_t map_mid_y;

    uint32_t moving_samples_count = 0;

    int32_t delta;
    uint32_t fastest_lap = UINT32_MAX;
    
    uint16_t lap_count = 0;

    bool in_sf_gate = false;
    bool wait_first_cross = true;

    int64_t prev_sf_proj = 0;
    uint32_t prev_t = 0;   
    bool has_prev_sf_proj = false;

    std::size_t last_ref_idx{};

    void startTimer();
    void resetTimer(uint32_t offset_ms = 0);

    std::pair<int32_t, int32_t> gpstoxy(int32_t& lat, int32_t& lon);

    std::tuple<Point, std::size_t, int32_t, int32_t, int64_t, int64_t> findStartFinishPoint(std::size_t& p0_idx, int64_t eps);

    void findFirstPos(int32_t& lat, int32_t& lon, int32_t& height, int32_t& velN, int32_t& velE, int32_t& headMot);
    void learning(int32_t& lat, int32_t& lon, int32_t& height, int32_t& velN, int32_t& velE, int32_t& headMot);
    void normal(int32_t& lat, int32_t& lon, int32_t& height, int32_t& velN, int32_t& velE, int32_t& headMot);

    std::function<void(ScreenId)> _request_screen_callback;
    std::function<void(const TrackData&)> _request_track_save_callback;
    std::function<void(const Cords*)> _request_fastest_lap_save_callback;
    std::function<void(const Cords*)> _request_session_log_append_callback;

    void session_state_changed(SessionState destination_state);
public:
    TrackSession() = default;
    TrackSession(std::function<void(ScreenId)> request_screen_callback);

    void set_request_screen_callback(std::function<void(ScreenId)> request_screen_callback);
    void set_request_track_save_callback(std::function<void(const TrackData&)> request_track_save_callback);
    void set_request_fastest_lap_save_callback(std::function<void(const Cords*)> request_fastest_lap_save_callback);
    void set_request_session_log_append_callback(std::function<void(const Cords*)> request_session_log_append_callback);

    void start();

    void processData(int32_t& lat, int32_t& lon, int32_t& height, int32_t& velN, int32_t& velE, int32_t& headMot,
                     uint8_t fixType = 3, bool gnssFixOK = true, uint32_t sAcc = 0);   

    int32_t getDelta();
    const Cords& getRefLap() const;
};

} 