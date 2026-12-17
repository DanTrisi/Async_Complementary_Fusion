/*

     _                           _____          _
    / \   ___ _   _ _ __   ___  |  ___|   _ ___(_) ___  _ __
   / _ \ / __| | | | '_ \ / __| | |_ | | | / __| |/ _ \| '_ \
  / ___ \\__ \ |_| | | | | (__  |  _|| |_| \__ \ | (_) | | | |
 /_/   \_\___/\__, |_| |_|\___| |_|   \__,_|___/_|\___/|_| |_|
              |___/

# Creation date: 2026-12-09T16:36:17.281+0100
# NOTICE: MADS Version 3.0.0
*/

// Mandatory included headers
#include <filter.hpp>
#include <nlohmann/json.hpp>
#include <pugg/Kernel.h>

// other includes as needed here
#include "async_fusion.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <sstream>
#include <vector>

// Define the name of the plugin
#ifndef PLUGIN_NAME
#define PLUGIN_NAME "async_fusion"
#endif

// Load the namespaces
using namespace std;
using json = nlohmann::json;

// static constants

static constexpr double kMaxGap = 1.0; // [s] larger |dt| between drivers = time jump
// [ticks] larger |increment| in one driver step = counter reset or corrupted data
// (1/4 wheel turn in ~8 ms, about 17 m/s)
static constexpr std::int64_t kMaxTicksStep = 1024;
// Lever arm used on the robot to compute Htracker from Htracker_raw [m], tracker frame
// (constant to 1e-7 m over test_3.bag). Default of htc.lever_arm: with it and
// htc.yaw_offset = 0 the plugin reproduces Htracker. The 2026-12 calibration
// (Robot Parameters Calibration/ in the project) measured [0.5285, 0.3960] and 0.1166 rad.
static constexpr double kLeverArmRobot[2] = {0.670, 0.31742};

//   _____                 _   _
//  |  ___|   _ _ __   ___| |_(_) ___  _ __  ___
//  | |_ | | | | '_ \ / __| __| |/ _ \| '_ \/ __|
//  |  _|| |_| | | | | (__| |_| | (_) | | | \__ \
//  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/

// Seconds since local midnight of the publisher, from timestamp.$date
// ("2026-10-08T08:29:49.126+0200"). nullopt if missing or malformed. Never throws.

static std::optional<double> stamp_s(json const &msg) {
    auto iterator = msg.find("timestamp"); // find returns end() if the key is not found
    if (iterator == msg.end() || !iterator->is_object())
        return std::nullopt; // no value in std::optional
    auto d = iterator->find("$date");
    if (d == iterator->end() || !d->is_string())
        return std::nullopt;
    std::string const &s = d->get_ref<std::string const &>();
    int h, m;
    double sec;
    // time zone is ignored (it is at the end)
    // Y-M-D are ignored by the * in %*d
    if (std::sscanf(s.c_str(), "%*d-%*d-%*dT%d:%d:%lf", &h, &m, &sec) != 3)
        return std::nullopt;
    if (h < 0 || h >= 24 || m < 0 || m >= 60 || sec < 0 || sec >= 61)
        return std::nullopt;
    return 3600.0 * h + 60.0 * m + sec;
}

// numeric value > 0 of obj[key], nullopt otherwise. Never throws.
static std::optional<double> positive(json const &obj, char const *key) {
    auto it = obj.find(key);
    if (it == obj.end())
        return std::nullopt;
    if (!it->is_number())
        return std::nullopt;
    double value = it->get<double>();
    if (!(value > 0) || !std::isfinite(value))
        return std::nullopt;
    return value;
}

// finite numeric value of obj[key] (any sign), nullopt otherwise. Never throws.
static std::optional<double> finite(json const &obj, char const *key) {
    auto it = obj.find(key);
    if (it == obj.end() || !it->is_number())
        return std::nullopt;
    double const value = it->get<double>();
    if (!std::isfinite(value))
        return std::nullopt;
    return value;
}

/*
integer encoders[key] of a driver message as int64, nullopt if missing or not an integer. Never
throws.
*/
static std::optional<std::int64_t> encoder_ticks(json const &msg, char const *key) {
    auto it = msg.find("encoders");
    if (it == msg.end() || !it->is_object()) {
        return std::nullopt;
    }
    auto it2 = it->find(key);
    if (it2 == it->end() || !it2->is_number_integer()) {
        return std::nullopt;
    }
    return it2->get<std::int64_t>();
}

// Tracker pose of an htc message, from Htracker_raw (the tracker itself): planar
// position [m] and the four entries of pose.R in the horizontal plane. The plugin moves
// it to the wheel midpoint with its own lever arm (wheel_midpoint). Htracker, the
// midpoint computed on the robot with a hardcoded lever arm, is not used: the
// 2026-12 calibration found that lever arm wrong. nullopt if anything is missing or
// not numeric. Never throws.
struct HtcPose {
    double x, y, r00, r01, r10, r11;
};
static std::optional<HtcPose> htc_pose(json const &msg) {
    auto tr = msg.find("Htracker_raw");
    if (tr == msg.end() || !tr->is_object())
        return std::nullopt;
    auto pose = tr->find("pose");
    if (pose == tr->end() || !pose->is_object())
        return std::nullopt;
    auto pos = pose->find("position");
    auto R = pose->find("R");
    if (pos == pose->end() || !pos->is_array() || pos->size() < 2 || R == pose->end() ||
        !R->is_array() || R->size() != 3)
        return std::nullopt;
    json const &row0 = (*R)[0], &row1 = (*R)[1];
    if (!row0.is_array() || !row1.is_array() || row0.size() != 3 || row1.size() != 3)
        return std::nullopt;
    json const *v[6] = {&(*pos)[0], &(*pos)[1], &row0[0], &row0[1], &row1[0], &row1[1]};
    for (json const *e : v)
        if (!e->is_number() || !std::isfinite(e->get<double>()))
            return std::nullopt;
    return HtcPose{v[0]->get<double>(), v[1]->get<double>(), v[2]->get<double>(),
                   v[3]->get<double>(), v[4]->get<double>(), v[5]->get<double>()};
}

// Wheel midpoint from the tracker pose: p_m = p_raw - R d, d = [d_x, d_y, 0] the lever
// arm in the tracker frame (only the horizontal rows of R are needed, d_z = 0).
static void wheel_midpoint(HtcPose const &hp, double d_x, double d_y, double &x, double &y) {
    x = hp.x - (hp.r00 * d_x + hp.r01 * d_y);
    y = hp.y - (hp.r10 * d_x + hp.r11 * d_y);
}

// shortest readable text of a double, e.g. 0.088 -> "0.088"
static std::string fmt(double v) {
    std::ostringstream os;
    os << v;
    return os.str();
}

//   ____  _             _              _
//  |  _ \| |_   _  __ _(_)_ __     ___| | __ _ ___ ___
//  | |_) | | | | |/ _` | | '_ \   / __| |/ _` / __/ __|
//  |  __/| | |_| | (_| | | | | | | (__| | (_| \__ \__ \_
//  |_|   |_|\__,_|\__, |_|_| |_|  \___|_|\__,_|___/___(_)
//                 |___/

class Async_fusionPlugin : public Filter<json, json> {

public:
    using Filter::Filter; // inherit constructors

    string kind() override {
        return PLUGIN_NAME;
    } // used by the plugin loader

    /*
    Parameters:
    - input message payload
    - topic of the message
    - binary data (e.g. images) unuseful for this plugin
    */
    return_type load_data(json const &input, string topic = "",
                          vector<unsigned char> const *blob = nullptr) override {
        try {
            if (!_configured) {
                _error = _config_error;
                return return_type::critical;
            }
            if (topic != "driver" && topic != "calibrated_imu" && topic != "htc")
                return return_type::retry; // unknown topic: ignore silently

            auto t = stamp_s(input);
            if (!t) {
                _error = "no valid timestamp.$date in '" + topic + "' message";
                return return_type::error;
            }
            if (topic == "htc") {
                auto hp = htc_pose(input);
                if (!hp) {
                    _error = "htc message without a numeric Htracker_raw.pose.position / R";
                    return return_type::error;
                }
                double yaw = 0; // NOT pose.attitude[2]: on the bag it differs by up to pi
                if (!yaw_from_rotation(hp->r00, hp->r10, yaw)) {
                    _error = "htc: tracker x axis almost vertical, yaw undefined: sample ignored";
                    return return_type::error;
                }
                yaw = wrap_pi(yaw + _htc_yaw_offset); // robot heading = tracker yaw + alpha
                double x = 0, y = 0;
                wheel_midpoint(*hp, _htc_lever_x, _htc_lever_y, x, y);
                if (!_fusion.onHtc(*t, x, y, yaw)) {
                    _error = "non-increasing htc timestamp: sample ignored";
                    return return_type::error;
                }
                ++_n_htc;
                return return_type::retry; // only the driver should call the process()
            }
            if (topic == "calibrated_imu") {
                auto omega = finite(input, "gyro"); // [rad/s] yaw rate, CCW positive
                if (!omega) {
                    _error = "calibrated_imu message without a numeric gyro";
                    return return_type::error;
                }
                if (!_fusion.onImu(*t, *omega)) {
                    _error = "non-increasing calibrated_imu timestamp: sample ignored";
                    return return_type::error;
                }
                ++_n_imu;
                return return_type::retry; // only the driver should call the process()
            }
            // driver
            std::optional<std::int64_t> l_count = encoder_ticks(input, "left");
            std::optional<std::int64_t> r_count = encoder_ticks(input, "right");
            if (!l_count || !r_count) {
                _error = "driver message without integer encoders.left/right";
                return return_type::error;
            }
            _l_count = *l_count;
            _r_count = *r_count;
            _t_in = *t;
            // copied as they are into the output, so a replay keeps the bag's time
            auto ts = input.find("timestamp"); // present: stamp_s() validated it
            _timestamp = ts != input.end() ? *ts : json(nullptr);
            auto tc = input.find("timecode"); // may be missing
            _timecode = tc != input.end() ? *tc : json(nullptr);
            return return_type::success;
        } catch (std::exception const &e) {
            _error = std::string("async_fusion: load_data: ") + e.what();
            return return_type::error;
        } catch (...) {
            _error = "async_fusion: unknown error in load_data()";
            return return_type::error;
        }
    }

    /*
    Parameters:
    - empty output variable (the one that is published by the filter)
    - binary data (e.g. images) unuseful for this plugin
    */
    return_type process(json &out, vector<unsigned char> *blob = nullptr) override {
        try {
            out.clear();
            if (!_t_prev) {
                restart(); // first driver: time and encoder reference, pose = 0
                return return_type::retry;
            }
            double dt = _t_in - *_t_prev;
            if (dt < -43200) {
                dt += 86400;
            }
            if (dt < -kMaxGap || dt > kMaxGap) {
                _error = "time jump of " + to_string(dt) + " s: re-initialised";
                restart();
                return return_type::error;
            }
            if (-kMaxGap <= dt && dt <= 0) {
                _error = "non-increasing driver timestamp (dt = " + to_string(dt) + " )";
                return return_type::error;
            }
            // encoder plausibility: more than kMaxTicksStep in one step means a
            // counter reset or corrupted data, not motion
            std::int64_t const dl = _l_count - _fusion.getLastLCounter();
            std::int64_t const dr = _r_count - _fusion.getLastRCounter();
            if (std::llabs(dl) > kMaxTicksStep || std::llabs(dr) > kMaxTicksStep) {
                _error = "encoder jump of " + to_string(dl) + " / " + to_string(dr) +
                         " ticks (left / right) in one step: re-initialised";
                restart();
                return return_type::error;
            }

            _fusion.onDriver(_t_in, _l_count, _r_count);
            Pose const &p = _fusion.getPose();

            // fused pose: arena frame once the first HTC sample arrived, odometry frame before
            out["pose"] = {{"x", p.x}, {"y", p.y}, {"yaw", p.delta}}; // [m], [m], [rad] unwrapped
            Pose const &ch = _fusion.getChain();
            Pose const cr = _fusion.getCorrection();
            out["chain"] = {{"x", ch.x}, {"y", ch.y}, {"yaw", ch.delta}};      // encoder-gyro
            out["correction"] = {{"on", _fusion.correctionOn()},             // pose = chain + c
                                 {"x", cr.x}, {"y", cr.y}, {"yaw", cr.delta}};
            out["odom"] = {{"ds", _fusion.getDS()},                      // last step [m]
                           {"d_delta", _fusion.getDDelta()}};            // last step, encoders [rad]
            AttitudeStep const &a = _fusion.getStep(); // encoder-gyro fusion of this step
            out["attitude"] = {{"d_delta_E", a.d_delta_E},   // [rad]
                               {"d_delta_G", a.d_delta_G},   // [rad], 0 if !gyro_ok
                               {"d_delta_EG", a.d_delta_EG}, // [rad] used for the pose
                               {"mu", a.mu},
                               {"rho", a.rho},
                               {"xi", a.xi},
                               {"w_gyro", a.w_gyro},
                               {"gyro_ok", a.gyro_ok}};
            HtcStatus const &hs = _fusion.getHtcStatus();
            if (_fusion.hasHtc()) { // last received HTC sample, arena frame, and its fate
                HtcSample const &h = _fusion.getHtc();
                out["htc"] = {{"x", h.x},
                              {"y", h.y},
                              {"yaw", h.yaw},             // unwrapped
                              {"age", hs.age},            // [s] since the last ACCEPTED sample
                              {"stale", hs.stale},        // correction coasting
                              {"accepted", hs.last_accepted}, // the last sample passed the gate
                              {"n_accepted", hs.accepted},
                              {"n_rejected", hs.rejected},
                              {"n_resyncs", hs.resyncs}};
            }
            out["t"] = _t_in;     // [s] since midnight, of this driver message
            out["dt"] = dt;        // [s] since the previous driver message
            out["n_imu"] = _n_imu; // IMU messages received since the previous driver
            out["n_htc"] = _n_htc; // HTC messages since the previous driver
            // the driver's time, so a bag replay publishes the bag's time, not the PC's
            if (!_timestamp.is_null())
                out["timestamp"] = _timestamp;
            if (!_timecode.is_null())
                out["timecode"] = _timecode;

            _t_prev = _t_in;
            _n_htc = _n_imu = 0;
            if (!_agent_id.empty())
                out["agent_id"] = _agent_id;
            if (hs.stale) { // published, with the reason attached under 'warning'
                _error = "HTC lost for " + fmt(hs.age) + " s: correction coasting";
                return return_type::warning;
            }
            return return_type::success;
        } catch (std::exception const &e) {
            _error = std::string("async_fusion: process: ") + e.what();
            return return_type::error;
        } catch (...) {
            _error = "async_fusion: unknown error in process()";
            return return_type::error;
        }
    }

    /*
    Called once at startup
    Parameters:
    - sections from mads.ini, agent_name, agent_id
    */
    void set_params(const json &params) override {
        try {
            Filter::set_params(params);
            // Defaults for parameters
            _params["ticks_per_rev"] = 4096;
            Parameters const def; // defaults of the encoder-gyro fusion
            _params["imu"]["bias"] = def.gyro_bias;       // nested: merge_patch keeps sigma_gyro
            _params["imu"]["max_age"] = def.gyro_max_age; //   from the INI next to these
            _params["imu"]["scale"] = def.gyro_scale;
            _params["xi_straight"] = def.xi_straight;
            _params["xi_turn"] = def.xi_turn;
            _params["rho_speed_ref"] = def.rho_speed_ref;
            _params["rho_function"] = def.rho_gauss ? "gauss" : "tanh";
            _params["fc_delta"] = def.fc_delta;
            _params["fc_p"] = def.fc_p;
            _params["htc"]["timeout"] = def.htc_timeout;
            _params["htc"]["gate_yaw"] = def.gate_yaw;
            _params["htc"]["gate_pos"] = def.gate_pos;
            _params["htc"]["gate_pos_rate"] = def.gate_pos_rate;
            _params["htc"]["gate_resync"] = def.gate_resync;
            _params["htc"]["init_samples"] = def.init_samples;
            _params["htc"]["coast_order"] = def.coast_order;
            _params["htc"]["lever_arm"] = {kLeverArmRobot[0], kLeverArmRobot[1]};
            _params["htc"]["yaw_offset"] = 0.0;

            _params.merge_patch(params);

            // Check mandatory parameters
            std::string bad;
            auto add = [&bad](char const *k) { bad += bad.empty() ? k : std::string(", ") + k; };

            auto t = positive(_params, "ticks_per_rev");
            if (!t)
                add("ticks_per_rev");

            auto r = positive(_params, "wheel_radius");
            if (!r)
                add("wheel_radius");

            auto w = positive(_params, "wheel_base");
            if (!w)
                add("wheel_base");

            std::optional<double> s, bias, max_age, scale;
            auto it = _params.find("imu");
            if (it != _params.end() && it->is_object()) {
                s = positive(*it, "sigma_gyro");
                bias = finite(*it, "bias"); // any sign
                max_age = positive(*it, "max_age");
                scale = positive(*it, "scale");
            }
            if (!s)
                add("imu.sigma_gyro");
            if (!bias)
                add("imu.bias (finite number)");
            if (!max_age)
                add("imu.max_age");
            if (!scale)
                add("imu.scale");

            auto xs = finite(_params, "xi_straight");
            if (!xs || *xs < 0)
                add("xi_straight (>= 0)");
            auto xt = finite(_params, "xi_turn");
            if (!xt || *xt < 0)
                add("xi_turn (>= 0)");
            auto vr = positive(_params, "rho_speed_ref");
            if (!vr)
                add("rho_speed_ref");
            std::optional<bool> rho_gauss;
            auto rf = _params.find("rho_function");
            if (rf != _params.end() && rf->is_string()) {
                if (*rf == "tanh")
                    rho_gauss = false;
                else if (*rf == "gauss")
                    rho_gauss = true;
            }
            if (!rho_gauss)
                add("rho_function (\"tanh\" or \"gauss\")");
            auto fd = positive(_params, "fc_delta");
            if (!fd)
                add("fc_delta");
            auto fp = positive(_params, "fc_p");
            if (!fp)
                add("fc_p");
            std::optional<double> h_to, h_gy, h_gp, h_gr, h_rs, h_in;
            auto hit = _params.find("htc");
            if (hit != _params.end() && hit->is_object()) {
                h_to = positive(*hit, "timeout");
                h_gy = positive(*hit, "gate_yaw");
                h_gp = positive(*hit, "gate_pos");
                h_gr = finite(*hit, "gate_pos_rate");
                h_rs = positive(*hit, "gate_resync");
                auto in = hit->find("init_samples");
                if (in != hit->end() && in->is_number_integer() && in->get<int>() >= 1)
                    h_in = in->get<int>();
            }
            if (!h_to)
                add("htc.timeout");
            if (!h_gy)
                add("htc.gate_yaw");
            if (!h_gp)
                add("htc.gate_pos");
            if (!h_gr || *h_gr < 0)
                add("htc.gate_pos_rate (>= 0)");
            if (!h_rs)
                add("htc.gate_resync");
            if (!h_in)
                add("htc.init_samples (integer >= 1)");
            std::optional<int> h_co;
            if (hit != _params.end() && hit->is_object()) {
                auto co = hit->find("coast_order");
                if (co != hit->end() && co->is_number_integer() && co->get<int>() >= 0 &&
                    co->get<int>() <= 2)
                    h_co = co->get<int>();
            }
            if (!h_co)
                add("htc.coast_order (0, 1 or 2)");
            std::optional<double> lever_x, lever_y, yaw_off;
            if (hit != _params.end() && hit->is_object()) {
                auto la = hit->find("lever_arm");
                if (la != hit->end() && la->is_array() && la->size() == 2 &&
                    (*la)[0].is_number() && (*la)[1].is_number() &&
                    std::isfinite((*la)[0].get<double>()) && std::isfinite((*la)[1].get<double>())) {
                    lever_x = (*la)[0].get<double>();
                    lever_y = (*la)[1].get<double>();
                }
                yaw_off = finite(*hit, "yaw_offset");
            }
            if (!lever_x)
                add("htc.lever_arm ([d_x, d_y], finite numbers)");
            if (!yaw_off || std::fabs(*yaw_off) > kPi)
                add("htc.yaw_offset (finite, |value| <= pi)");

            if (bad.empty()) {
                _sigma_gyro = *s;
                _configured = true;
                _config_error.clear();
                _fusion_parameters = Parameters{*r, *w, *t, *bias, *max_age, *xs, *xt, *vr};
                _fusion_parameters.fc_delta = *fd;
                _fusion_parameters.fc_p = *fp;
                _fusion_parameters.rho_gauss = *rho_gauss;
                _fusion_parameters.sigma_gyro = *s;
                _fusion_parameters.htc_timeout = *h_to;
                _fusion_parameters.gate_yaw = *h_gy;
                _fusion_parameters.gate_pos = *h_gp;
                _fusion_parameters.gate_pos_rate = *h_gr;
                _fusion_parameters.gate_resync = *h_rs;
                _fusion_parameters.init_samples = static_cast<int>(*h_in);
                _fusion_parameters.coast_order = *h_co;
                _fusion_parameters.gyro_scale = *scale;
                _htc_lever_x = *lever_x;
                _htc_lever_y = *lever_y;
                _htc_yaw_offset = *yaw_off;
                _fusion = AsyncFusion(_fusion_parameters);
            } else {
                _configured = false;
                _config_error = "async_fusion: missing or invalid (> 0 unless stated): " + bad;
                _error = _config_error;
            }
            _t_prev.reset();
            _n_imu = _n_htc = 0;

        } catch (std::exception const &e) {
            _configured = false;
            _config_error = std::string("async_fusion: ") + e.what();
            _error = _config_error;
        } catch (...) {
            _configured = false;
            _config_error = "async_fusion: unknown error in set_params";
            _error = _config_error;
        }
    }

    // Information at the startup
    map<string, string> info() override {
        if (!_configured)
            return {{"ERROR", _config_error}};

        return {
            {"wheel_radius [m]", fmt(_fusion_parameters.wheel_radius)},
            {"wheel_base [m]", fmt(_fusion_parameters.wheel_base)},
            {"ticks_per_rev [ticks/rev]", fmt(_fusion_parameters.ticks_per_rev)},
            {"imu.sigma_gyro [rad/s]", fmt(_sigma_gyro)},
            {"imu.bias [rad/s]", fmt(_fusion_parameters.gyro_bias)},
            {"imu.max_age [s]", fmt(_fusion_parameters.gyro_max_age)},
            {"imu.scale", fmt(_fusion_parameters.gyro_scale)},
            {"htc.lever_arm [m] / yaw_offset [rad]",
             "[" + fmt(_htc_lever_x) + ", " + fmt(_htc_lever_y) + "] / " + fmt(_htc_yaw_offset)},
            {"xi_straight / xi_turn", fmt(_fusion_parameters.xi_straight) + " / " +
                                          fmt(_fusion_parameters.xi_turn)},
            {"rho = f_rho(v / rho_speed_ref [m/s])",
             std::string(_fusion_parameters.rho_gauss ? "1 - exp(-x^2)" : "tanh(x)") + ", " +
                 fmt(_fusion_parameters.rho_speed_ref)},
            {"htc gate yaw [rad] / pos [m] + [m/s]",
             fmt(_fusion_parameters.gate_yaw) + " + 3*sigma_gyro*T / " +
                 fmt(_fusion_parameters.gate_pos) + " + " + fmt(_fusion_parameters.gate_pos_rate) +
                 "*T"},
            {"htc timeout / resync [s], init samples",
             fmt(_fusion_parameters.htc_timeout) + " / " + fmt(_fusion_parameters.gate_resync) +
                 ", " + std::to_string(_fusion_parameters.init_samples)},
            {"fc_delta / fc_p [Hz]",
             fmt(_fusion_parameters.fc_delta) + " / " + fmt(_fusion_parameters.fc_p)},
            {"time base", "timestamp.$date (s since midnight)"},
        };
    }

private:
    // the current driver becomes the time and encoder reference; pose back to 0
    void restart() {
        _t_prev = _t_in;
        _n_imu = 0;
        _n_htc = 0;
        _fusion.reset(_t_in, _l_count, _r_count);
    }

    bool _configured = false;
    std::string _config_error;
    // validated parameters, also shown by info()
    Parameters _fusion_parameters;
    double _sigma_gyro = 0;        // [rad/s]
    double _htc_lever_x = 0, _htc_lever_y = 0; // [m] tracker position from the wheel midpoint,
                                                //     tracker frame (htc.lever_arm)
    double _htc_yaw_offset = 0;                 // [rad] robot heading - tracker yaw
    std::optional<double> _t_prev; // previous driver time [s]
    double _t_in = 0;              // current driver time [s]
    unsigned _n_imu = 0, _n_htc = 0;
    std::int64_t _l_count = 0, _r_count = 0; // encoder counts of the current driver [ticks]
    json _timestamp, _timecode;               // of the current driver, copied to the output
    AsyncFusion _fusion;
};

/*
  ____  _             _             _      _
 |  _ \| |_   _  __ _(_)_ __     __| |_ __(_)_   _____ _ __
 | |_) | | | | |/ _` | | '_ \   / _` | '__| \ \ / / _ \ '__|
 |  __/| | |_| | (_| | | | | | | (_| | |  | |\ V /  __/ |
 |_|   |_|\__,_|\__, |_|_| |_|  \__,_|_|  |_| \_/ \___|_|
                |___/
Enable the class as plugin
*/
MADS_REGISTER_PLUGINS(Async_fusionPlugin);

/*
                  _
  _ __ ___   __ _(_)_ __
 | '_ ` _ \ / _` | | '_ \
 | | | | | | (_| | | | | |
 |_| |_| |_|\__,_|_|_| |_|

*/

// Test executable: the same source built as a program (see CMakeLists.txt).
//   async_fusion                        run the self-checking tests (exit 1 on failure)
//   async_fusion --replay inputs.jsonl  replay a recording, see async_fusion_replay.hpp
#include "async_fusion_replay.hpp"
#include "async_fusion_tests.hpp"

int main(int argc, char const *argv[]) {
    if (argc >= 3 && std::string(argv[1]) == "--replay")
        return af_replay::replay(argc, argv);
    int const failures = af_test::run_all();
    cout << (failures ? "TESTS FAILED: " + to_string(failures) : string("ALL TESTS PASSED"))
         << endl;
    return failures ? 1 : 0;
}
