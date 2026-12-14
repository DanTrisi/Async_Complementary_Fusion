// Offline replay mode of the test executable (async_fusion --replay ...). Not a
// standalone header: it is included at the end of async_fusion.cpp, after the
// plugin class.
#pragma once

namespace af_replay {
// Offline replay (step 7): feeds a recording made with
//   mads echo driver calibrated_imu htc --jsonl > inputs.jsonl
// to the plugin in the recorded order, without broker, and prints every published
// frame as one JSON line on stdout. Deterministic, a few seconds for a whole bag.
//   async_fusion --replay inputs.jsonl [key=value ...] [--drop-htc FROM:TO ...]
// key=value sets a parameter (dotted keys for tables: htc.gate_yaw=0.2); values
// are parsed as JSON. --drop-htc removes the HTC samples between FROM and TO seconds
// after the first message (simulated outages).
int replay(int argc, char const *argv[]) {
    json params = {{"wheel_radius", 0.088}, {"wheel_base", 0.88}, {"imu", {{"sigma_gyro", 0.01}}}};
    std::vector<std::pair<double, double>> drops;
    for (int i = 3; i < argc; ++i) {
        std::string const a = argv[i];
        if (a == "--drop-htc" && i + 1 < argc) {
            double from = 0, to = 0;
            if (std::sscanf(argv[++i], "%lf:%lf", &from, &to) == 2)
                drops.push_back({from, to});
            continue;
        }
        auto const eq = a.find('=');
        if (eq == std::string::npos)
            continue;
        std::string key = a.substr(0, eq), val = a.substr(eq + 1);
        json v = json::parse(val, nullptr, false);
        if (v.is_discarded())
            v = val;
        std::string ptr = "/" + key;
        for (char &c : ptr)
            if (c == '.')
                c = '/';
        params[json::json_pointer(ptr)] = v;
    }
    Async_fusionPlugin f;
    f.set_params(params);
    for (auto const &kv : f.info())
        std::cerr << kv.first << ": " << kv.second << "\n";
    std::ifstream in(argv[2]);
    if (!in) {
        std::cerr << "cannot open " << argv[2] << "\n";
        return 2;
    }
    std::string line;
    std::optional<double> t0;
    unsigned n_in = 0, n_out = 0, n_err = 0, n_drop = 0;
    while (std::getline(in, line)) {
        json r = json::parse(line, nullptr, false);
        if (r.is_discarded() || !r.is_object() || !r.contains("payload") || !r.contains("topic"))
            continue;
        std::string const topic = r["topic"].get<std::string>();
        json const &msg = r["payload"];
        auto t = stamp_s(msg);
        if (t && !t0)
            t0 = *t;
        if (topic == "htc" && t && t0) {
            bool drop = false;
            for (auto const &d : drops)
                drop = drop || (*t - *t0 >= d.first && *t - *t0 < d.second);
            if (drop) {
                ++n_drop;
                continue;
            }
        }
        ++n_in;
        return_type rt = f.load_data(msg, topic);
        if (rt == return_type::critical) {
            std::cerr << "critical: " << f.error() << "\n";
            return 1;
        }
        if (rt != return_type::success && rt != return_type::warning) {
            n_err += rt == return_type::error;
            continue;
        }
        json out;
        rt = f.process(out);
        if (rt == return_type::success || rt == return_type::warning) {
            std::cout << out.dump() << "\n";
            ++n_out;
        }
        n_err += rt == return_type::error;
    }
    std::cerr << n_in << " messages in, " << n_out << " frames out, " << n_err << " errors, "
              << n_drop << " HTC samples dropped\n";
    return 0;
}
} // namespace af_replay
