#include "../webserver.h"
#include "autotrack.h"
#include "image/jpeg_utils.h"
#include "logger.h"
#include "utils/format.h"
#include "utils/time.h"
#include <cmath>

namespace
{
    std::string format_duration_hms(double seconds)
    {
        long long s = (long long)std::llround(std::abs(seconds));
        long long d = s / 86400;
        s %= 86400;
        long long h = s / 3600;
        s %= 3600;
        long long m = s / 60;
        s %= 60;
        std::string out;
        if (d > 0)
            out += std::to_string(d) + "d ";
        if (h > 0 || d > 0)
            out += std::to_string(h) + "h ";
        if (m > 0 || h > 0 || d > 0)
            out += std::to_string(m) + "m ";
        out += std::to_string(s) + "s";
        return out;
    }

    bool parse_query_str(const std::string &uri, const std::string &key, std::string &out)
    {
        auto qpos = uri.find('?');
        if (qpos == std::string::npos)
            return false;
        std::string q = uri.substr(qpos + 1);
        std::string prefix = key + "=";
        size_t pos = 0;
        while (pos < q.size())
        {
            size_t amp = q.find('&', pos);
            std::string pair = (amp == std::string::npos) ? q.substr(pos) : q.substr(pos, amp - pos);
            if (pair.rfind(prefix, 0) == 0)
            {
                out = pair.substr(prefix.size());
                return true;
            }
            if (amp == std::string::npos)
                break;
            pos = amp + 1;
        }
        return false;
    }

    bool parse_query_double(const std::string &uri, const std::string &key, double &out)
    {
        std::string val;
        if (!parse_query_str(uri, key, val))
            return false;
        try
        {
            size_t idx = 0;
            double d = std::stod(val, &idx);
            if (idx > 0 && std::isfinite(d))
            {
                out = d;
                return true;
            }
        }
        catch (const std::exception &)
        {
            return false;
        }
        return false;
    }
}

void AutoTrackApp::setup_webserver()
{
    // If requested, boot up webserver
    if (d_settings.contains("http_server"))
    {
        std::string http_addr = d_settings["http_server"].get<std::string>();

        webserver::handle_callback = [this]()
        {
            nlohmann::json p;

            live_pipeline_mtx.lock();
            if (live_pipeline)
            {
                p["live_pipeline"] = live_pipeline->getModulesStats();
            }
            live_pipeline_mtx.unlock();

            p["object_tracker"] = object_tracker.getStatus();
            p["frequency"] = source_ptr ? source_ptr->get_frequency() : frequency_hz;
            p["server_time"] = satdump::getTime();
            p["device"] = {
                {"name", selected_src.name},
                {"started", is_started},
                {"samplerate", source_ptr ? source_ptr->get_samplerate() : current_samplerate},
                {"frequency", source_ptr ? source_ptr->get_frequency() : frequency_hz},
            };
            p["polar_plot"] = object_tracker.getPolarPlotData();
            p["schedule"] = auto_scheduler.getScheduleData(satdump::getTime());
            p["fft_enabled"] = bool(fft_plot != nullptr);
            if (d_settings.contains("qth"))
                p["qth"] = d_settings["qth"];

            vfos_mtx.lock();
            if (vfo_list.size() > 0)
            {
                for (auto &vfo : vfo_list)
                {
                    auto &pos = p["vfos"][vfo.id];
                    pos["frequency"] = vfo.freq;
                    if (vfo.selected_pipeline.id != "")
                    {
                        pos["live_pipeline"] = vfo.live_pipeline->getModulesStats();
                    }
                    if (vfo.file_sink)
                    {
                        pos["recording"]["written_size"] = vfo.file_sink->get_written();
                        pos["recording"]["written_raw_size"] = vfo.file_sink->get_written_raw();
                    }
                }
            }
            vfos_mtx.unlock();

            if (is_recording)
            {
                p["recording"]["written_size"] = file_sink->get_written();
                p["recording"]["written_raw_size"] = file_sink->get_written_raw();
            }

            return p.dump();
        };

        webserver::add_polarplot_handler = true;

        webserver::handle_callback_polarplot = [this]() -> std::vector<uint8_t>
        {
            auto img = object_tracker.getPolarPlotImg();
            std::vector<uint8_t> vec = image::save_jpeg_mem(img);
            return vec;
        };

        if (d_parameters.contains("fft_enable") && d_parameters["fft_enable"])
        {
            webserver::handle_callback_fft = [this]() -> std::vector<uint8_t>
            {
                if (!web_fft_is_enabled)
                {
                    splitter->set_enabled("fft", true);
                    web_fft_is_enabled = true;
                    logger->trace("Enabling FFT");
                }
                web_last_fft_access = time(nullptr);
                auto img = fft_plot->drawImg(512, 512);
                std::vector<uint8_t> vec = image::save_jpeg_mem(img);
                return vec;
            };

            webserver::handle_callback_fft_json = [this](std::string uri) -> std::string
            {
                if (!web_fft_is_enabled)
                {
                    splitter->set_enabled("fft", true);
                    web_fft_is_enabled = true;
                    logger->trace("Enabling FFT");
                }
                web_last_fft_access = time(nullptr);
                double req_center = 0.0;
                double req_span = 0.0;
                parse_query_double(uri, "center", req_center);
                if (parse_query_double(uri, "span", req_span) && req_span < 0.0)
                    req_span = 0.0;
                nlohmann::json d = fft_plot ? fft_plot->getData(512, req_center, req_span) : nlohmann::json::object();
                if ((!d.contains("center_hz") || d["center_hz"].get<double>() == 0) && source_ptr)
                    d["center_hz"] = (double)frequency_hz;
                if ((!d.contains("bandwidth_hz") || d["bandwidth_hz"].get<double>() == 0) && source_ptr)
                    d["bandwidth_hz"] = (double)current_samplerate;
                d["sdr_started"] = is_started;
                d["server_time"] = satdump::getTime();
                return d.dump();
            };

            webserver::handle_callback_waterfall = [this](std::string uri) -> std::vector<uint8_t>
            {
                std::string mode;
                parse_query_str(uri, "mode", mode);
                double win_d = 120.0;
                parse_query_double(uri, "win", win_d);
                int win_sec = std::clamp((int)std::lround(win_d), 1, WF_MAX_SECONDS);
                return serialize_waterfall(mode == "doppler", win_sec);
            };
        }

        webserver::handle_callback_schedule = [this]() -> std::vector<uint8_t>
        {
            auto img = auto_scheduler.getScheduleImage(512, satdump::getTime());
            std::vector<uint8_t> vec = image::save_jpeg_mem(img);
            return vec;
        };

        webserver::handle_callback_html = [this](std::string uri) -> std::string
        {
            if (uri == "/status")
            {
                live_pipeline_mtx.lock();
                auto status = object_tracker.getStatus();
                std::string rot_engaged;
                std::string rot_tracking;
                std::string aos_in;
                std::string los_in;
                std::string fft;

                time_t cache_buster = time(nullptr);

                if (status["rotator_engaged"].get<bool>() == true)
                    rot_engaged = "<span class=\"fakeinput true\">engaged</span>";
                else
                    rot_engaged = "<span class=\"fakeinput false\">not engaged</span>";

                if (status["rotator_tracking"].get<bool>() == true)
                    rot_tracking = "<span class=\"fakeinput true\">tracking</span>";
                else
                    rot_tracking = "<span class=\"fakeinput false\">not tracking</span>";

                if (status["next_event_is_aos"].get<bool>() == true)
                {
                    aos_in = " (in <span class=\"fakeinput\">" + format_duration_hms(status["next_event_in"].get<double>()) + "</span>)";
                    los_in = "";
                }
                else
                {
                    los_in = " (in <span class=\"fakeinput\">" + format_duration_hms(status["next_event_in"].get<double>()) + "</span>)";
                    aos_in = "";
                }

                if (d_parameters.contains("fft_enable") && d_parameters["fft_enable"])
                    fft = (std::string) "<h2>FFT</h2><img id=\"img-fft\" src=\"fft.jpeg?r=" + std::to_string(cache_buster) + "\" class=\"resp-img\" height=\"600\" width=\"600\" />";

                std::string schedule = (std::string) "<h2>Schedule</h2><img id=\"img-schedule\" src=\"schedule.jpeg?r=" + std::to_string(cache_buster) + "\" class=\"resp-img\" height=\"80\" width=\"600\" />";
                bool use_lt = auto_scheduler.getAutoTrackCfg().use_localtime;
                std::string tz_lbl = use_lt ? " Local" : " UTC";
                std::string now_str = satdump::timestamp_to_string(satdump::getTime(), use_lt) + tz_lbl;

                std::string page =
                    (std::string) "<h2>Device</h2><p>Current time: <span class=\"fakeinput\">" + now_str + "</span></p>" +
                    "<p>Hardware: <span class=\"fakeinput\">" + selected_src.name + "</span></p>" + "<p>Started: <span class=\"fakeinput\">" +
                    std::string(is_started ? "YES" : "NO") + "</span></p>" + "<p>Sample rate: <span class=\"fakeinput\">" + std::to_string(source_ptr->get_samplerate() / 1e6) + "</span> Msps</p>" +
                    "<p>Frequency: <span class=\"fakeinput\">" + std::to_string(source_ptr->get_frequency() / 1e6) + "</span> MHz</p>" + "<h2>Object Tracker</h2>" +
                    "<div class=\"image-div\"><img id=\"img-polarplot\" src=\"polarplot.jpeg?r=" + std::to_string(cache_buster) + "\" width=256 height=256/></div>" + "<p>Next AOS time: <span class=\"fakeinput\">" +
                    satdump::timestamp_to_string(status["next_aos_time"].get<double>(), use_lt) + tz_lbl + "</span>" + aos_in + "</p>" +
                    "<p>Next LOS time: <span class=\"fakeinput\">" + satdump::timestamp_to_string(status["next_los_time"].get<double>(), use_lt) + tz_lbl + "</span>" +
                    los_in + "</p>" + "<p>Current object: <span class=\"fakeinput\">" + status["object_name"].get<std::string>() + "</span></p>" + "<p>Current position:<br />" +
                    "Azimuth <span class=\"fakeinput\">" + satdump::svformat("%.2f", (status["sat_current_pos"]["az"].get<double>())) + "</span> °<br />Elevation <span class=\"fakeinput\">" +
                    satdump::svformat("%.2f", (status["sat_current_pos"]["el"].get<double>())) + "</span> °<br /> Range <span class=\"fakeinput\">" +
                    (status.contains("sat_current_range") ? satdump::svformat("%.2f", status["sat_current_range"].get<double>()) : std::string("N/A")) + "</span> km</p>" + "<h2>Rotator Control</h2>" + "<p>Status:" + rot_engaged +
                    ", <span class=\"fakeinput false\">" + rot_tracking + "</span></p>" + "<p>Azimuth: requested <span class=\"fakeinput\">" +
                    satdump::svformat("%.2f", (status["rot_current_req_pos"]["az"].get<double>())) + "</span> °, actual <span class=\"fakeinput\">" +
                    satdump::svformat("%.2f", (status["rot_current_pos"]["az"].get<double>())) + "</span> °</p>" + "<p>Elevation: requested <span class=\"fakeinput\">" +
                    satdump::svformat("%.2f", (status["rot_current_req_pos"]["el"].get<double>())) + "</span> °, actual <span class=\"fakeinput\">" +
                    satdump::svformat("%.2f", (status["rot_current_pos"]["el"].get<double>())) + "</span> °</p>" + schedule + fft;

                live_pipeline_mtx.unlock();
                return page;
            }
            else if (uri == "/")
            {
                return std::string(
                    R"SD_HTML_HEAD(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>SatDump Live</title><style>
:root{--bg:#0d1016;--panel:#151a23;--panel2:#1c222e;--line:#2b3446;--text:#e6edf7;--dim:#8e9ab0;--accent:#4cc9f0;--ok:#38d399;--warn:#f59e0b;--bad:#ef4444;--track:#fb923c;--sel:#ffffff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;font-size:14px;line-height:1.4}
.wrap{max-width:1280px;margin:0 auto;padding:12px 16px 24px}
header{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:10px;padding:10px 14px;background:var(--panel);border:1px solid var(--line);border-radius:8px;margin-bottom:12px}
.title-row{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.title{font-size:1.1rem;font-weight:700;letter-spacing:.02em}
.pill{display:inline-flex;align-items:center;gap:5px;padding:2px 8px;border-radius:999px;font-size:.75rem;font-weight:700;border:1px solid var(--line);background:var(--panel2);color:var(--dim)}
.pill.live{border-color:var(--ok);color:var(--ok);background:rgba(56,211,153,.1)}
.pill.aos{border-color:var(--warn);color:var(--warn);background:rgba(245,158,11,.14)}
.pill.bad{border-color:var(--bad);color:var(--bad);background:rgba(239,68,68,.12)}
.clock-box{display:flex;align-items:center;gap:10px;flex-wrap:wrap;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
.clock{font-size:1rem;font-weight:700;color:var(--accent)}
.btn-grp{display:inline-flex;border:1px solid var(--line);border-radius:6px;overflow:hidden}
.btn{background:var(--panel2);color:var(--dim);border:none;border-right:1px solid var(--line);padding:4px 9px;font-size:.75rem;font-weight:600;cursor:pointer}
.btn:last-child{border-right:none}
.btn:hover{color:var(--text);background:#252d3c}
.btn.on{background:var(--accent);color:#081018}
.grid{display:grid;grid-template-columns:repeat(12,minmax(0,1fr));gap:12px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:12px;display:flex;flex-direction:column;gap:8px;min-width:0}
.c4{grid-column:span 4}.c5{grid-column:span 5}.c7{grid-column:span 7}.c8{grid-column:span 8}.c12{grid-column:span 12}
@media(max-width:960px){
  .c4,.c5,.c7,.c8{grid-column:span 12}
  .m-target{order:1}.m-tl{order:2}.m-passes{order:3}.m-sky{order:4}.m-fft{order:5}.m-sdr{order:6}.m-rot{order:7}
  .wrap{padding:6px 8px 20px}
  header{padding:6px 10px;gap:6px;margin-bottom:6px}
  .title{font-size:.95rem}.clock{font-size:.82rem}#hdr-hw{display:none}
  .grid{gap:8px}.card{padding:8px 10px;gap:5px}.ch{padding-bottom:4px;gap:6px}
  .btn{padding:3px 7px;font-size:.72rem}.legend{gap:5px 8px;font-size:.7rem}
  #polar-hint,.hide-sm{display:none}
  .fft-wrap{min-height:260px}
}
@media(max-width:600px){.plain-link{display:none}}
@media(max-width:440px){.sh-dop{display:none}}
.sky-hud{display:flex;align-items:center;justify-content:space-between;gap:4px 10px;flex-wrap:wrap;padding:5px 8px;background:var(--panel2);border:1px solid var(--line);border-radius:6px;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:.8rem}
.sh-name{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;font-weight:700;color:var(--text);max-width:44%;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.sh-cd{font-weight:700;color:var(--accent)}.sh-cd.aos{color:var(--warn)}
.sh-ang{color:var(--dim);font-size:.76rem}.sh-ang strong{color:var(--text);font-size:.92rem;font-weight:700}.sh-ang strong.up{color:var(--ok)}
.sh-dop{color:var(--ok);font-size:.74rem}
.track-exit{display:none}
.ch{display:flex;align-items:center;justify-content:space-between;gap:8px;border-bottom:1px solid var(--line);padding-bottom:6px;flex-wrap:wrap}
.ch h2{margin:0;font-size:.82rem;text-transform:uppercase;letter-spacing:.08em;color:var(--dim)}
.kv{display:grid;grid-template-columns:auto 1fr;gap:4px 12px;font-size:.86rem}
.kv dt{color:var(--dim)}
.kv dd{margin:0;text-align:right;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;overflow-wrap:anywhere}
.big-cd{font-size:1.35rem;font-weight:700;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;color:var(--accent)}
.tz{display:inline-block;padding:0 4px;margin-left:4px;font-size:.68rem;font-weight:700;border-radius:3px;background:var(--panel2);border:1px solid var(--line);color:var(--dim);vertical-align:middle}
.polar-wrap{position:relative;width:100%;max-width:340px;margin:0 auto;aspect-ratio:1/1}
.polar-wrap svg{width:100%;height:100%;display:block;cursor:crosshair;user-select:none}
.fft-wrap{position:relative;width:100%;flex:1 1 auto;min-height:390px}
.fft-wrap canvas{position:absolute;inset:0;width:100%;height:100%;display:block;border-radius:6px;background:#090c11;border:1px solid var(--line);cursor:crosshair}
body.track-mode{height:100vh;height:100dvh;overflow:hidden}
body.track-mode .wrap{max-width:none;height:100%;padding:4px 6px;display:flex;flex-direction:column;overflow:hidden}
body.track-mode header,body.track-mode .m-target,body.track-mode .m-tl,body.track-mode .m-passes,body.track-mode .m-sdr,body.track-mode .m-rot{display:none}
body.track-mode .grid{flex:1 1 0;min-height:0;display:flex;flex-direction:column;gap:6px}
body.track-mode .card{padding:6px 8px;gap:4px}
body.track-mode .m-sky{order:1;flex:1 1 52%;min-height:0;height:auto;max-height:none}
body.track-mode .m-fft{order:2;flex:1 1 48%;min-height:0;height:auto;max-height:none}
body.track-mode .polar-wrap{flex:1 1 0;min-height:0;width:100%;max-width:none;aspect-ratio:auto}
body.track-mode .polar-wrap svg{position:absolute;inset:0;width:100%;height:100%}
body.track-mode .fft-wrap{flex:1 1 0;min-height:120px;height:auto}
body.track-mode #polar-hint{display:none}
body.track-mode .track-exit{display:inline-flex;align-items:center}
@media(max-height:720px){body.track-mode .m-sky .legend,body.track-mode #fft-legend{display:none}}
@media(orientation:landscape) and (max-height:540px){body.track-mode .grid{flex-direction:row}body.track-mode .m-sky{flex:1 1 46%}body.track-mode .m-fft{flex:1 1 54%}}
.tl-wrap{position:relative;width:100%;overflow-x:auto}
.tl-wrap svg{width:100%;min-width:560px;display:block}
.tl-pass{cursor:pointer}
.tip{position:fixed;z-index:50;pointer-events:none;background:rgba(13,16,22,.96);border:1px solid var(--accent);border-radius:6px;padding:6px 8px;font-size:.78rem;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;color:var(--text);white-space:pre;box-shadow:0 6px 20px rgba(0,0,0,.55);display:none}
.legend{display:flex;flex-wrap:wrap;gap:10px;font-size:.75rem;color:var(--dim)}
.lg-i{display:inline-flex;align-items:center;gap:5px}
.lg-sw{width:10px;height:10px;border-radius:2px;display:inline-block}
.tbl-wrap{overflow-x:auto}
table{width:100%;border-collapse:collapse;font-size:.82rem}
th,td{padding:6px 8px;border-bottom:1px solid var(--line);text-align:left;white-space:nowrap}
th{color:var(--dim);font-size:.72rem;text-transform:uppercase;letter-spacing:.06em}
td.num,th.num{text-align:right;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
tr.pass-row{cursor:pointer}
tr.pass-row.past{color:var(--dim);opacity:.66}
tr.pass-row.past:hover{opacity:.92;background:var(--panel2)}
tr.pass-row:hover{background:var(--panel2)}
tr.pass-row.hov{opacity:1;background:rgba(76,201,240,.08)}
tr.pass-row.act{background:rgba(245,158,11,.12)}
tr.pass-row.hl{opacity:1;background:rgba(76,201,240,.18);box-shadow:inset 3px 0 0 var(--accent)}
.sub-muted{color:var(--dim);font-size:.78rem}
</style></head><body><div class="wrap">
<header>
  <div class="title-row">
    <span class="title">SatDump Live</span>
    <span id="hdr-state" class="pill">LOADING</span>
    <span id="hdr-hw" class="sub-muted"></span>
  </div>
  <div class="clock-box">
    <span id="hdr-clock" class="clock">--:--:-- UTC</span>
    <div class="btn-grp" title="Timestamp display timezone">
      <button type="button" class="btn on" id="tz-utc">UTC</button>
      <button type="button" class="btn" id="tz-loc">Local</button>
    </div>
    <button type="button" class="btn" id="track-toggle" style="border:1px solid var(--line);border-radius:6px" title="Fullscreen Radar + FFT hand-tracking view">Track</button>
    <a href="/status" class="sub-muted plain-link" style="text-decoration:none;border:1px solid var(--line);padding:3px 7px;border-radius:6px">Plain view</a>
  </div>
</header>
)SD_HTML_HEAD")
                + std::string(R"SD_HTML_BODY(<div class="grid">
  <section class="card c4 m-target">
    <div class="ch"><h2>Target &amp; Next Pass</h2><span id="t-cd-pill" class="pill">--</span></div>
    <div id="t-cd" class="big-cd">--</div>
    <dl class="kv">
      <dt>Target</dt><dd id="t-name">--</dd>
      <dt>Next AOS</dt><dd id="t-aos">--</dd>
      <dt>Next LOS</dt><dd id="t-los">--</dd>
      <dt>Max Elevation</dt><dd id="t-maxel">--</dd>
      <dt>Az / El / Range</dt><dd id="t-pos">--</dd>
      <dt>Live Doppler</dt><dd id="t-dop-live">--</dd>
      <dt>Pass Doppler Range</dt><dd id="t-dop-rng">--</dd>
    </dl>
  </section>
  <section class="card c4 m-sdr">
    <div class="ch"><h2>SDR &amp; Decoder</h2><span id="d-started" class="pill">--</span></div>
    <dl class="kv">
      <dt>Hardware</dt><dd id="d-hw">--</dd>
      <dt>Center Freq</dt><dd id="d-freq">--</dd>
      <dt>Sample Rate</dt><dd id="d-sps">--</dd>
      <dt>Recording</dt><dd id="d-rec">--</dd>
    </dl>
    <div id="d-vfos" class="sub-muted"></div>
  </section>
  <section class="card c4 m-rot">
    <div class="ch"><h2>Rotator</h2><span id="r-status" class="pill">--</span></div>
    <dl class="kv">
      <dt>Requested Az / El</dt><dd id="r-req">--</dd>
      <dt>Actual Az / El</dt><dd id="r-act">--</dd>
      <dt>Az / El Rate</dt><dd id="r-rate">--</dd>
    </dl>
  </section>

  <section class="card c5 m-sky">
    <div class="ch"><h2>Sky Track (Az / El)</h2><div style="display:flex;gap:6px;align-items:center"><span id="polar-preview-pill" class="pill live" style="display:none"></span><button type="button" class="btn" id="polar-preview-clear" style="display:none;border:1px solid var(--line);border-radius:6px">Live</button><span id="polar-hint" class="sub-muted">Hover for Az/El &amp; pass point</span><button type="button" class="btn on track-exit" id="track-exit" style="border:1px solid var(--line);border-radius:6px" title="Exit hand-tracking split view">Exit</button></div></div>
    <div id="sky-hud" class="sky-hud">
      <span id="sh-name" class="sh-name">--</span>
      <span id="sh-cd" class="sh-cd">--</span>
      <span class="sh-ang">AZ <strong id="sh-az">--&deg;</strong></span>
      <span class="sh-ang">EL <strong id="sh-el">--&deg;</strong></span>
      <span id="sh-dop" class="sh-dop">--</span>
    </div>
    <div class="polar-wrap"><svg id="polar-svg" viewBox="0 0 320 320" preserveAspectRatio="xMidYMid meet"></svg></div>
    <div class="legend">
      <span class="lg-i"><span class="lg-sw" style="background:var(--track)"></span>Pass arc</span>
      <span class="lg-i"><span class="lg-sw" style="background:var(--bad)"></span>Satellite</span>
      <span class="lg-i"><span class="lg-sw" style="background:var(--accent)"></span>Rotator</span>
      <span class="lg-i" id="polar-minel-lg" style="display:none"><span class="lg-sw" style="background:var(--warn)"></span><span id="polar-minel-txt">Min El</span></span>
    </div>
  </section>
  <section class="card c7 m-fft" id="fft-card">
    <div class="ch">
      <h2>RF Spectrum (FFT)</h2>
      <div style="display:flex;gap:6px;flex-wrap:wrap;align-items:center">
        <div class="btn-grp" title="Frequency span">
          <button type="button" class="btn on" data-span="0">Full</button>
          <button type="button" class="btn" data-span="doppler" id="span-doppler" title="Zoom to 2x expected pass Doppler shift">Doppler</button>
        </div>
        <div class="btn-grp" title="Compressed waterfall window">
          <button type="button" class="btn" data-wf="0">WF Off</button>
          <button type="button" class="btn on" data-wf="120">2m</button>
          <button type="button" class="btn" data-wf="300">5m</button>
          <button type="button" class="btn" data-wf="600">10m</button>
        </div>
        <button type="button" class="btn" id="fft-peak" style="border:1px solid var(--line);border-radius:6px">Peak<span class="hide-sm"> Hold</span></button>
      </div>
    </div>
    <div class="fft-wrap"><canvas id="fft-cv"></canvas></div>
    <div id="fft-legend" class="legend"></div>
  </section>

  <section class="card c12 m-tl">
    <div class="ch">
      <h2>Schedule Timeline</h2>
      <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap">
        <span class="sub-muted hide-sm">Height = Max El (0°–90°)</span>
        <div class="btn-grp">
          <button type="button" class="btn on" data-win="43200">12h</button>
          <button type="button" class="btn" data-win="86400">24h</button>
          <button type="button" class="btn" data-win="172800">48h</button>
        </div>
      </div>
    </div>
    <div class="tl-wrap"><svg id="tl-svg"></svg></div>
  </section>
  <section class="card c12 m-passes">
    <div class="ch"><h2>Passes</h2><span id="pass-count" class="sub-muted">--</span></div>
    <div class="tbl-wrap">
      <table>
        <thead><tr><th>Satellite</th><th>Status</th><th>Countdown</th><th>AOS</th><th>LOS</th><th class="num">Duration</th><th class="num">Max El</th><th class="num">Freq</th></tr></thead>
        <tbody id="pass-tbody"></tbody>
      </table>
    </div>
  </section>
</div>
<div id="tip" class="tip"></div>
</div>
)SD_HTML_BODY")
                + std::string(R"SD_HTML_SCRIPT(<script>
(function(){
'use strict';
const C_KM_S=299792.458;
const $=id=>document.getElementById(id);
const tip=$('tip');
const PREF_KEY='satdump_live_prefs_v1';
function loadPrefs(){
  try{
    const raw=localStorage.getItem(PREF_KEY);
    return raw?JSON.parse(raw):{};
  }catch(_){return {};}
}
function savePrefs(){
  try{
    localStorage.setItem(PREF_KEY,JSON.stringify({spanMode,wfWinSec,showPeak,tlWinSec,tzMode}));
  }catch(_){}
}
const savedPrefs=loadPrefs();
let state=null,fftData=null,peakBins=null,peakStartHz=0,peakEndHz=0;
let showPeak=Boolean(savedPrefs.showPeak);
let spanMode=(savedPrefs.spanMode==='doppler')?'doppler':'0';
let wfWinSec=[0,120,300,600].includes(Number(savedPrefs.wfWinSec))?Number(savedPrefs.wfWinSec):120;
let tlWinSec=[43200,86400,172800].includes(Number(savedPrefs.tlWinSec))?Number(savedPrefs.tlWinSec):43200;
let tzMode=(savedPrefs.tzMode==='local'||savedPrefs.tzMode==='utc')?savedPrefs.tzMode:'utc';
let tzInitialized=(savedPrefs.tzMode==='local'||savedPrefs.tzMode==='utc');
let selectedPassKey='',hoverPassKey='',srvOffsetMs=0;
let lastFftMeta={centerHz:0,bwHz:0,targetHz:0,specH:0,wfTop:0,wfH:0,nowSec:0,padL:46,padT:12,padB:20,pw:0,wfCurves:[]};
let wfHistory=[],wfFloorDb=null,wfDirty=true;
let wfCanvas=document.createElement('canvas'),wfKey='';
const WF_MAX_SEC=620;
const WF_LUT=(()=>{
  const stops=[
    [0.00, 9,  12,  17],
    [0.20, 20, 28,  72],
    [0.45, 22, 118, 156],
    [0.65, 34, 211, 238],
    [0.83, 245,158, 11],
    [1.00, 254,249, 195]
  ];
  const lut=new Uint8Array(256*3);
  for(let i=0;i<256;i++){
    const t=i/255;
    let a=stops[0],b=stops[stops.length-1];
    for(let s=0;s<stops.length-1;s++){
      if(t>=stops[s][0]&&t<=stops[s+1][0]){a=stops[s];b=stops[s+1];break;}
    }
    const f=(b[0]>a[0])?(t-a[0])/(b[0]-a[0]):0;
    lut[i*3]=Math.round(a[1]+(b[1]-a[1])*f);
    lut[i*3+1]=Math.round(a[2]+(b[2]-a[2])*f);
    lut[i*3+2]=Math.round(a[3]+(b[3]-a[3])*f);
  }
  return lut;
})();
const passKey=p=>`${p.norad}_${Math.round(p.aos_time)}`;
const allSchedulePasses=()=>[...(state?.schedule?.past_passes||[]),...(state?.schedule?.passes||[])];
const getSelectedPass=()=>selectedPassKey?(allSchedulePasses().find(p=>passKey(p)===selectedPassKey)||null):null;
function isLivePass(p){
  if(!p||p.past)return false;
  const passes=state?.schedule?.passes||[];
  if(p.active)return true;
  const hasAct=passes.some(x=>x.active);
  const firstSel=passes.find(x=>x.selected);
  if(!hasAct&&firstSel&&passKey(firstSel)===passKey(p))return true;
  const ot=state?.object_tracker||{};
  if(ot.object_norad&&ot.object_norad===p.norad&&ot.next_aos_time>0&&Math.abs(ot.next_aos_time-p.aos_time)<60)return true;
  return false;
}
function syncHoverClasses(){
  document.querySelectorAll('#pass-tbody tr.pass-row').forEach(tr=>{
    tr.classList.toggle('hov', Boolean(hoverPassKey)&&tr.dataset.k===hoverPassKey);
  });
  document.querySelectorAll('#tl-svg .tl-pass').forEach(el=>{
    const isHov=Boolean(hoverPassKey)&&el.dataset.k===hoverPassKey;
    const isSel=Boolean(selectedPassKey)&&el.dataset.k===selectedPassKey;
    if(isSel){el.setAttribute('stroke','#4cc9f0');el.setAttribute('stroke-width','2.5');}
    else if(isHov){el.setAttribute('stroke','#93c5fd');el.setAttribute('stroke-width','2');}
    else{
      const defSel=el.dataset.sel==='1';
      el.setAttribute('stroke',defSel?'#fff':'none');
      el.setAttribute('stroke-width',defSel?'1.5':'0');
    }
  });
}
function selectPass(key,scrollList){
  const target=allSchedulePasses().find(p=>passKey(p)===key);
  if(target&&isLivePass(target)){selectedPassKey='';}
  else{selectedPassKey=(selectedPassKey===key?'':key);}
  renderPolar();renderTimeline();renderPassTable();
  if(scrollList&&selectedPassKey){
    const tr=document.querySelector(`#pass-tbody tr.pass-row[data-k="${selectedPassKey}"]`);
    if(tr)tr.scrollIntoView({block:'nearest',behavior:'smooth'});
  }
}

const fmtNum=(v,d=2)=>Number.isFinite(v)?v.toFixed(d):'--';
const fmtMhz=hz=>(Number(hz)/1e6).toFixed(4);
const pad2=n=>n<10?'0'+n:''+n;
function fmtDur(sec){
  if(!Number.isFinite(sec))return '--';
  const neg=sec<0;
  let s=Math.round(Math.abs(sec));
  const d=Math.floor(s/86400); s%=86400;
  const h=Math.floor(s/3600); s%=3600;
  const m=Math.floor(s/60); s%=60;
  const parts=[];
  if(d)parts.push(d+'d');
  if(h||d)parts.push(h+'h');
  if(m||h||d)parts.push(m+'m');
  parts.push(s+'s');
  return (neg?'-':'')+parts.join(' ');
}
function fmtTs(epochSec,withDate=true){
  if(!Number.isFinite(epochSec)||epochSec<=0)return '--';
  const dt=new Date(epochSec*1000);
  const utc=(tzMode==='utc');
  const Y=utc?dt.getUTCFullYear():dt.getFullYear();
  const M=pad2((utc?dt.getUTCMonth():dt.getMonth())+1);
  const D=pad2(utc?dt.getUTCDate():dt.getDate());
  const h=pad2(utc?dt.getUTCHours():dt.getHours());
  const m=pad2(utc?dt.getUTCMinutes():dt.getMinutes());
  const s=pad2(utc?dt.getUTCSeconds():dt.getSeconds());
  const tag=utc?'UTC':'Local';
  return (withDate?`${Y}-${M}-${D} `:'')+`${h}:${m}:${s} <span class="tz">${tag}</span>`;
}
function fmtTsPlain(epochSec){
  if(!Number.isFinite(epochSec)||epochSec<=0)return '--';
  const dt=new Date(epochSec*1000);
  const utc=(tzMode==='utc');
  const h=pad2(utc?dt.getUTCHours():dt.getHours());
  const m=pad2(utc?dt.getUTCMinutes():dt.getMinutes());
  const s=pad2(utc?dt.getUTCSeconds():dt.getSeconds());
  return `${h}:${m}:${s} ${utc?'UTC':'Local'}`;
}
function fmtBytes(b){
  if(!Number.isFinite(b)||b<=0)return '0 B';
  const u=['B','KB','MB','GB'];let i=0;
  while(b>=1024&&i<u.length-1){b/=1024;i++;}
  return b.toFixed(i?1:0)+' '+u[i];
}
function showTip(x,y,txt){
  tip.textContent=txt;tip.style.display='block';
  const pad=12,w=tip.offsetWidth,h=tip.offsetHeight;
  let left=x+pad,top=y+pad;
  if(left+w>window.innerWidth-6)left=Math.max(6,x-w-pad);
  if(top+h>window.innerHeight-6)top=Math.max(6,y-h-pad);
  tip.style.left=left+'px';tip.style.top=top+'px';
}
function hideTip(){tip.style.display='none';}
function satColor(norad){
  const hues=[195,35,145,280,50,330,170,15,220,90];
  return `hsl(${hues[Math.abs(norad)%hues.length]},82%,60%)`;
}
function targetFreqHz(){
  const ot=state?.object_tracker||{}, sch=state?.schedule||{};
  const passes=sch.passes||[], tracked=sch.tracked||[];
  const norad=ot.object_norad||0;
  const activeP=passes.find(p=>p.active&&p.frequencies?.length);
  if(activeP)return activeP.frequencies[0];
  const noradP=norad?passes.find(p=>p.norad===norad&&p.frequencies?.length):null;
  if(noradP)return noradP.frequencies[0];
  const selP=passes.find(p=>p.selected&&p.frequencies?.length)||passes.find(p=>p.frequencies?.length);
  if(selP)return selP.frequencies[0];
  const tr=norad?tracked.find(t=>t.norad===norad):tracked[0];
  if(tr?.downlinks?.length)return tr.downlinks[0].frequency;
  const vfoKeys=Object.keys(state?.vfos||{});
  if(vfoKeys.length&&state.vfos[vfoKeys[0]]?.frequency)return state.vfos[vfoKeys[0]].frequency;
  return state?.device?.frequency||state?.frequency||fftData?.center_hz||0;
}
function dopplerBandHz(f0){
  const ot=state?.object_tracker||{};
  let rrMin=ot.next_pass_min_range_rate||0, rrMax=ot.next_pass_max_range_rate||0;
  let estimated=false;
  if(rrMin===0&&rrMax===0&&f0>0){rrMin=-7.6;rrMax=7.6;estimated=true;}
  return {dfLow:-f0*rrMax/C_KM_S,dfHigh:-f0*rrMin/C_KM_S,estimated};
}
function getDesiredView(){
  const d=fftData||{};
  const fullCenter=d.center_hz||state?.device?.frequency||state?.frequency||0;
  const fullBw=d.bandwidth_hz||state?.device?.samplerate||0;
  const f0=targetFreqHz();
  let reqSpanHz=0;
  if(spanMode==='doppler'){
    if(f0>0){
      const db=dopplerBandHz(f0);
      const maxShift=Math.max(Math.abs(db.dfLow),Math.abs(db.dfHigh),(db.dfHigh-db.dfLow)/2);
      reqSpanHz=Math.max(4000,Math.round(4*maxShift));
    }else{
      reqSpanHz=50000;
    }
  }else{
    reqSpanHz=Number(spanMode)||0;
  }
  const viewCenter=(reqSpanHz>0&&f0>0)?f0:fullCenter;
  const viewBw=(reqSpanHz>0&&fullBw>0)?Math.min(reqSpanHz,fullBw):(fullBw||reqSpanHz);
  return {fullCenter,fullBw,f0,reqSpanHz,centerHz:viewCenter,bwHz:viewBw};
}
function interpRangeRate(pts,t){
  if(!pts||!pts.length)return null;
  if(t<=pts[0].t)return pts[0].rr;
  if(t>=pts[pts.length-1].t)return pts[pts.length-1].rr;
  let lo=0,hi=pts.length-1;
  while(hi-lo>1){
    const mid=(lo+hi)>>1;
    if(pts[mid].t<=t)lo=mid;else hi=mid;
  }
  const a=pts[lo],b=pts[hi];
  const dt=b.t-a.t;
  if(dt<=0)return a.rr;
  return a.rr+((t-a.t)/dt)*(b.rr-a.rr);
}
function getWaterfallCurves(tMin,tMax){
  const curves=[],seen=new Set();
  const ot=state?.object_tracker||{};
  const liveF0=targetFreqHz();
  const livePts=(state?.polar_plot?.points)||[];
  if(liveF0>0&&livePts.length>1){
    const aos=livePts[0].t,los=livePts[livePts.length-1].t;
    if(los>=tMin&&aos<=tMax){
      const dk=`${ot.object_norad||0}_${Math.round(aos/60)}`;
      seen.add(dk);
      curves.push({name:ot.object_name||'Target',norad:ot.object_norad||0,f0:liveF0,pts:livePts,aos,los,primary:true});
    }
  }
  const sch=state?.schedule||{};
  const all=[...(sch.past_passes||[]),...(sch.passes||[])];
  for(const p of all){
    if(!Array.isArray(p.points)||p.points.length<2)continue;
    if(p.los_time<tMin||p.aos_time>tMax)continue;
    const f0=(p.frequencies&&p.frequencies.length)?p.frequencies[0]:0;
    if(!(f0>0))continue;
    const dk=`${p.norad}_${Math.round(p.aos_time/60)}`;
    if(seen.has(dk))continue;
    if(ot.object_norad&&ot.object_norad===p.norad&&ot.next_aos_time>0&&Math.abs(ot.next_aos_time-p.aos_time)<60)continue;
    seen.add(dk);
    curves.push({name:p.name||`#${p.norad}`,norad:p.norad,f0,pts:p.points,aos:p.aos_time,los:p.los_time,primary:Boolean(p.active)});
  }
  return curves;
}
function rebuildWaterfallCanvas(pw,wfH,viewStart,viewEnd,nowSec){
  if(pw<=0||wfH<=0||viewEnd<=viewStart)return;
  if(wfCanvas.width!==pw||wfCanvas.height!==wfH){wfCanvas.width=pw;wfCanvas.height=wfH;}
  const wctx=wfCanvas.getContext('2d');
  const img=wctx.createImageData(pw,wfH);
  const data=img.data;
  const grid=new Float32Array(pw*wfH);
  grid.fill(-1e9);
  const tMin=nowSec-wfWinSec;
  const viewBw=viewEnd-viewStart;
  const rowTmp=new Float32Array(pw);
  for(let i=0;i<wfHistory.length;i++){
    const s=wfHistory[i];
    if(s.t+1<tMin||s.t>nowSec+1)continue;
    const rTop=Math.max(0,Math.floor(((nowSec-(s.t+1))/wfWinSec)*wfH));
    let rBot=Math.min(wfH-1,Math.ceil(((nowSec-s.t)/wfWinSec)*wfH)-1);
    if(rBot<rTop)rBot=rTop;
    const sb=s.bins,n=sb.length;
    if(!n||s.fEnd<=s.fStart)continue;
    if(s.fEnd<viewStart||s.fStart>viewEnd)continue;
    const sBw=s.fEnd-s.fStart;
    const cStart=Math.max(0,Math.floor(((s.fStart-viewStart)/viewBw)*pw));
    const cEnd=Math.min(pw-1,Math.ceil(((s.fEnd-viewStart)/viewBw)*pw));
    rowTmp.fill(-1e9,cStart,cEnd+1);
    for(let c=cStart;c<=cEnd;c++){
      const fLo=viewStart+(c/pw)*viewBw;
      const fHi=viewStart+((c+1)/pw)*viewBw;
      let i0=Math.floor(((fLo-s.fStart)/sBw)*n);
      let i1=Math.ceil(((fHi-s.fStart)/sBw)*n);
      if(i0<0)i0=0;
      if(i1>n)i1=n;
      if(i1<=i0){
        const ic=Math.max(0,Math.min(n-1,Math.floor((((fLo+fHi)*0.5-s.fStart)/sBw)*n)));
        rowTmp[c]=sb[ic]*0.1;
      }else{
        let mx=-1e9;
        for(let k=i0;k<i1;k++){const val=sb[k]*0.1;if(val>mx)mx=val;}
        rowTmp[c]=mx;
      }
    }
    for(let r=rTop;r<=rBot;r++){
      const rowOff=r*pw;
      for(let c=cStart;c<=cEnd;c++){
        if(rowTmp[c]>grid[rowOff+c])grid[rowOff+c]=rowTmp[c];
      }
    }
  }
  const d=fftData||{};
  const baseFloor=(wfFloorDb!=null&&Number.isFinite(wfFloorDb))?wfFloorDb:(Number.isFinite(d.scale_min)?d.scale_min+20:-95);
  const vMin=baseFloor-4, vSpan=42;
  for(let p=0;p<pw*wfH;p++){
    const o=p*4;
    const val=grid[p];
    if(val<-1e8){
      data[o]=9;data[o+1]=12;data[o+2]=17;data[o+3]=255;
    }else{
      const idx=Math.max(0,Math.min(255,Math.round(((val-vMin)/vSpan)*255)))*3;
      data[o]=WF_LUT[idx];data[o+1]=WF_LUT[idx+1];data[o+2]=WF_LUT[idx+2];data[o+3]=255;
    }
  }
  wctx.putImageData(img,0,0);
  wfDirty=false;
}

function updateClock(){
  const nowSec=(Date.now()+srvOffsetMs)/1000;
  const dt=new Date(nowSec*1000), utc=(tzMode==='utc');
  const timePart=`${pad2(utc?dt.getUTCHours():dt.getHours())}:${pad2(utc?dt.getUTCMinutes():dt.getMinutes())}:${pad2(utc?dt.getUTCSeconds():dt.getSeconds())} ${utc?'UTC':'Local'}`;
  const datePart=`${utc?dt.getUTCFullYear():dt.getFullYear()}-${pad2((utc?dt.getUTCMonth():dt.getMonth())+1)}-${pad2(utc?dt.getUTCDate():dt.getDate())} `;
  $('hdr-clock').textContent=window.innerWidth<520?timePart:(datePart+timePart);
  if(state){
    const ot=state.object_tracker||{};
    if(ot.next_aos_time>0||ot.next_los_time>0){
      const rem=ot.next_event_is_aos?(ot.next_aos_time-nowSec):(ot.next_los_time-nowSec);
      if(Number.isFinite(rem)){
        const cdStr=fmtDur(Math.max(0,rem));
        $('t-cd').textContent=(ot.next_event_is_aos?'AOS in ':'LOS in ')+cdStr;
        const shCd=$('sh-cd');
        if(shCd)shCd.textContent=(ot.next_event_is_aos?'AOS ':'LOS ')+cdStr;
      }
    }
  }
}

function renderStatus(){
  if(!state)return;
  const ot=state.object_tracker||{}, dev=state.device||{}, sch=state.schedule||{};
  const nowSec=state.server_time||(Date.now()/1000);
  const f0=targetFreqHz();
  const isAos=!ot.next_event_is_aos&&ot.next_los_time>nowSec;
  const hs=$('hdr-state');
  if(!dev.started){hs.className='pill';hs.textContent='SDR IDLE';}
  else if(isAos){hs.className='pill aos';hs.textContent='AOS ACTIVE';}
  else{hs.className='pill live';hs.textContent='TRACKING';}
  $('hdr-hw').textContent=dev.name||'';

  const cdPill=$('t-cd-pill');
  cdPill.className='pill '+(isAos?'aos':'live');
  cdPill.textContent=isAos?'PASS IN PROGRESS':'NEXT PASS';
  const rem=ot.next_event_is_aos?(ot.next_aos_time-nowSec):(ot.next_los_time-nowSec);
  $('t-cd').textContent=(ot.next_aos_time>0||ot.next_los_time>0)?((ot.next_event_is_aos?'AOS in ':'LOS in ')+fmtDur(Math.max(0,rem))):'No pass scheduled';
  $('t-name').textContent=ot.object_name+(ot.object_norad?` (#${ot.object_norad})`:'');
  $('t-aos').innerHTML=fmtTs(ot.next_aos_time);
  $('t-los').innerHTML=fmtTs(ot.next_los_time);
  $('t-maxel').textContent=ot.next_pass_max_el>0?fmtNum(ot.next_pass_max_el,1)+'°':'--';
  const pos=ot.sat_current_pos||{};
  $('t-pos').textContent=`${fmtNum(pos.az,1)}° / ${fmtNum(pos.el,1)}° / ${ot.sat_current_range!=null?fmtNum(ot.sat_current_range,0)+' km':'--'}`;

  if($('sh-name'))$('sh-name').textContent=ot.object_name||'--';
  const shCd=$('sh-cd');
  if(shCd){
    shCd.className='sh-cd'+(isAos?' aos':'');
    shCd.textContent=(ot.next_aos_time>0||ot.next_los_time>0)?((ot.next_event_is_aos?'AOS ':'LOS ')+fmtDur(Math.max(0,rem))):'--';
  }
  if($('sh-az'))$('sh-az').textContent=fmtNum(pos.az,1)+'°';
  const shEl=$('sh-el');
  if(shEl){
    shEl.textContent=fmtNum(pos.el,1)+'°';
    shEl.className=(pos.el>0)?'up':'';
  }

  if(f0>0&&ot.sat_range_rate!=null){
    const df=-f0*ot.sat_range_rate/C_KM_S;
    $('t-dop-live').textContent=`${(df>=0?'+':'')}${(df/1000).toFixed(2)} kHz (${fmtMhz(f0+df)} MHz)`;
    if($('sh-dop'))$('sh-dop').textContent=`${(df>=0?'+':'')}${(df/1000).toFixed(1)}k`;
  }else{$('t-dop-live').textContent='--';if($('sh-dop'))$('sh-dop').textContent='--';}
  if(f0>0){
    const db=dopplerBandHz(f0);
    $('t-dop-rng').textContent=`${(db.dfLow/1000).toFixed(2)} .. +${(db.dfHigh/1000).toFixed(2)} kHz`+(db.estimated?' (est)':'');
  }else{$('t-dop-rng').textContent='--';}

  const ds=$('d-started');
  ds.className='pill '+(dev.started?'live':'');
  ds.textContent=dev.started?'STARTED':'STANDBY';
  $('d-hw').textContent=dev.name||'--';
  $('d-freq').textContent=(dev.frequency||state.frequency)?fmtMhz(dev.frequency||state.frequency)+' MHz':'--';
  $('d-sps').textContent=dev.samplerate?(dev.samplerate/1e6).toFixed(3)+' Msps':'--';
  const rec=state.recording;
  $('d-rec').textContent=rec?`${fmtBytes(rec.written_size)} (raw ${fmtBytes(rec.written_raw_size)})`:'Idle';
  const vfos=state.vfos||{};
  const vk=Object.keys(vfos);
  $('d-vfos').textContent=vk.length?'VFOs: '+vk.map(k=>`${k} @ ${fmtMhz(vfos[k].frequency)} MHz`).join(' · '):'No active VFOs';

  const rs=$('r-status');
  if(!ot.rotator_connected){rs.className='pill';rs.textContent='NOT CONNECTED';}
  else if(ot.rotator_tracking){rs.className='pill live';rs.textContent='TRACKING';}
  else if(ot.rotator_engaged){rs.className='pill aos';rs.textContent='ENGAGED';}
  else{rs.className='pill';rs.textContent='CONNECTED';}
  const rq=ot.rot_current_req_pos||{}, ra=ot.rot_current_pos||{};
  $('r-req').textContent=`${fmtNum(rq.az,1)}° / ${fmtNum(rq.el,1)}°`;
  $('r-act').textContent=`${fmtNum(ra.az,1)}° / ${fmtNum(ra.el,1)}°`;
  $('r-rate').textContent=(ot.sat_azimuth_rate!=null)?`${fmtNum(ot.sat_azimuth_rate,2)} / ${fmtNum(ot.sat_elevation_rate,2)} °/s`:'--';

  renderPolar();
  renderTimeline();
  renderPassTable();
  if(!state.fft_enabled&&$('fft-card'))$('fft-card').style.display='none';
}
)SD_HTML_SCRIPT")
                + std::string(R"SD_HTML_SCRIPT2(
function getPolarDisplay(){
  const sel=getSelectedPass();
  if(sel&&Array.isArray(sel.points)&&sel.points.length>1){
    return {pts:sel.points, isPreview:true, pass:sel};
  }
  return {pts:(state?.polar_plot?.points)||[], isPreview:false, pass:null};
}
function renderPolar(){
  const svg=$('polar-svg');if(!svg||!state)return;
  const cx=160,cy=160,R=132;
  const azelXY=(az,el)=>{
    const r=R*Math.max(0,Math.min(1,(90-Math.max(0,Math.min(90,el)))/90));
    const rad=az*Math.PI/180;
    return [cx+Math.sin(rad)*r, cy-Math.cos(rad)*r];
  };
  const ot=state.object_tracker||{};
  const disp=getPolarDisplay(), pts=disp.pts;
  const pill=$('polar-preview-pill'), clr=$('polar-preview-clear'), ph=$('polar-hint');
  if(pill&&clr&&ph){
    if(disp.isPreview&&disp.pass){
      const p=disp.pass;
      pill.textContent=`Preview: ${p.name} (${p.past?'Past':fmtTsPlain(p.aos_time)})`;
      pill.style.display='';clr.style.display='';ph.style.display='none';
    }else{
      pill.style.display='none';clr.style.display='none';ph.style.display='';
    }
  }
  const minEl=Number(state.schedule?.min_elevation||0);
  let h=`<circle cx="${cx}" cy="${cy}" r="${R}" fill="#090c11" stroke="#2b3446" stroke-width="1.5"/>`;
  [30,60].forEach(el=>{
    const rr=R*(90-el)/90;
    h+=`<circle cx="${cx}" cy="${cy}" r="${rr.toFixed(1)}" fill="none" stroke="#22303c" stroke-dasharray="3 3"/>`;
    h+=`<text x="${cx+4}" y="${(cy-rr+11).toFixed(1)}" fill="#6d7c94" font-size="10">${el}°</text>`;
  });
  if(minEl>0&&minEl<90){
    const rMin=R*(90-minEl)/90;
    const minLbl=minEl%1?minEl.toFixed(1):minEl.toFixed(0);
    const rMid=(R+rMin)/2, ringW=R-rMin;
    h+=`<circle cx="${cx}" cy="${cy}" r="${rMid.toFixed(2)}" fill="none" stroke="rgba(245,158,11,0.10)" stroke-width="${ringW.toFixed(2)}"/>`;
    h+=`<circle cx="${cx}" cy="${cy}" r="${rMin.toFixed(1)}" fill="none" stroke="#f59e0b" stroke-width="1.5" stroke-dasharray="5 3"/>`;
    const [lx,ly]=azelXY(225,minEl);
    h+=`<text x="${(lx-4).toFixed(1)}" y="${(ly+11).toFixed(1)}" fill="#f59e0b" font-size="10" font-weight="600" text-anchor="end">min ${minLbl}°</text>`;
  }
  const melLg=$('polar-minel-lg'), melTxt=$('polar-minel-txt');
  if(melLg&&melTxt){
    if(minEl>0&&minEl<90){melLg.style.display='';melTxt.textContent=`Min El ${minEl%1?minEl.toFixed(1):minEl.toFixed(0)}°`;}
    else{melLg.style.display='none';}
  }
  for(let a=0;a<360;a+=30){
    const [x,y]=azelXY(a,0);
    h+=`<line x1="${cx}" y1="${cy}" x2="${x.toFixed(1)}" y2="${y.toFixed(1)}" stroke="#1b2432" stroke-width="1"/>`;
  }
  [['N',cx,cy-R-5,'middle'],['E',cx+R+8,cy+4,'start'],['S',cx,cy+R+13,'middle'],['W',cx-R-8,cy+4,'end']].forEach(([l,x,y,anc])=>{
    h+=`<text x="${x}" y="${y}" fill="#9eb0ca" font-size="11" font-weight="700" text-anchor="${anc}">${l}</text>`;
  });
  [['NE',45],['SE',135],['SW',225],['NW',315]].forEach(([l,a])=>{
    const rad=a*Math.PI/180, rr=R+9;
    const x=cx+Math.sin(rad)*rr, y=cy-Math.cos(rad)*rr+3;
    h+=`<text x="${x.toFixed(1)}" y="${y.toFixed(1)}" fill="#5e6e87" font-size="9" font-weight="600" text-anchor="middle">${l}</text>`;
  });
  const sp=ot.sat_current_pos||{};
  if(pts.length>1){
    const arcCol=disp.isPreview?'#4cc9f0':'#fb923c';
    const d=pts.map((p,i)=>{const [x,y]=azelXY(p.az,p.el);return (i?'L':'M')+x.toFixed(1)+','+y.toFixed(1);}).join(' ');
    h+=`<path d="${d}" fill="none" stroke="${arcCol}" stroke-width="2.5" stroke-linecap="round"/>`;
    const pA=pts[0], pL=pts[pts.length-1];
    let pMax=pA; pts.forEach(p=>{if(p.el>pMax.el)pMax=p;});
    const [ax,ay]=azelXY(pA.az,pA.el),[lx,ly]=azelXY(pL.az,pL.el),[mx,my]=azelXY(pMax.az,pMax.el);
    if(!disp.isPreview&&!(sp.el>0)){
      h+=`<line x1="${cx}" y1="${cy}" x2="${ax.toFixed(1)}" y2="${ay.toFixed(1)}" stroke="rgba(56,211,153,0.3)" stroke-width="1.2" stroke-dasharray="3 3"/>`;
    }
    h+=`<circle cx="${ax.toFixed(1)}" cy="${ay.toFixed(1)}" r="4" fill="#38d399"/><text x="${(ax+6).toFixed(1)}" y="${(ay-4).toFixed(1)}" fill="#38d399" font-size="10" font-weight="700">AOS</text>`;
    h+=`<circle cx="${lx.toFixed(1)}" cy="${ly.toFixed(1)}" r="4" fill="#ef4444"/><text x="${(lx+6).toFixed(1)}" y="${(ly+4).toFixed(1)}" fill="#ef4444" font-size="10" font-weight="700">LOS</text>`;
    const mLx=Math.max(18,Math.min(290,mx+6)), mLy=Math.max(18,Math.min(308,my-5));
    h+=`<circle cx="${mx.toFixed(1)}" cy="${my.toFixed(1)}" r="3.5" fill="#fbbf24"/><text x="${mLx.toFixed(1)}" y="${mLy.toFixed(1)}" fill="#fbbf24" font-size="9.5" font-weight="700">${Math.round(pMax.el)}°</text>`;
  }
  if(!disp.isPreview&&sp.el>0){
    const [sx,sy]=azelXY(sp.az,sp.el);
    const [hx,hy]=azelXY(sp.az,0);
    h+=`<line x1="${cx}" y1="${cy}" x2="${hx.toFixed(1)}" y2="${hy.toFixed(1)}" stroke="rgba(239,68,68,0.4)" stroke-width="1.2" stroke-dasharray="4 3"/>`;
    h+=`<circle cx="${sx.toFixed(1)}" cy="${sy.toFixed(1)}" r="11" fill="rgba(239,68,68,0.28)"/>`;
    h+=`<circle cx="${sx.toFixed(1)}" cy="${sy.toFixed(1)}" r="6" fill="#ef4444" stroke="#fff" stroke-width="2"/>`;
  }
  if(!disp.isPreview&&ot.rotator_connected){
    const ra=ot.rot_current_pos||{}, rq=ot.rot_current_req_pos||{};
    const [rx,ry]=azelXY(ra.az,Math.max(0,ra.el));
    h+=`<circle cx="${rx.toFixed(1)}" cy="${ry.toFixed(1)}" r="7" fill="none" stroke="#4cc9f0" stroke-width="2"/>`;
    if(ot.rotator_engaged){
      const [qx,qy]=azelXY(rq.az,Math.max(0,rq.el));
      h+=`<path d="M${qx-6},${qy}h12M${qx},${qy-6}v12" stroke="#4cc9f0" stroke-width="1.5"/>`;
    }
  }
  h+=`<g id="polar-cross" style="display:none"><circle id="polar-snap" r="5" fill="none" stroke="#fff" stroke-width="1.5"/></g>`;
  svg.innerHTML=h;
}

$('polar-svg').onmousemove=function(ev){
  if(!state)return;
  const r=this.getBoundingClientRect();
  const s=Math.min(r.width,r.height);
  const ox=r.left+(r.width-s)/2, oy=r.top+(r.height-s)/2;
  const x=(ev.clientX-ox)*(320/s)-160, y=(ev.clientY-oy)*(320/s)-160;
  const dist=Math.hypot(x,y), R=132;
  if(dist>R+12){hideTip();return;}
  const clamped=Math.min(R,dist);
  const el=90*(1-clamped/R);
  let az=(Math.atan2(x,-y)*180/Math.PI+360)%360;
  const disp=getPolarDisplay(), pts=disp.pts;
  let best=null, bestD=999;
  const f0=(disp.isPreview&&disp.pass?.frequencies?.length)?disp.pass.frequencies[0]:targetFreqHz();
  for(const p of pts){
    const pr=R*(90-Math.max(0,p.el))/90, rad=p.az*Math.PI/180;
    const d=Math.hypot(Math.sin(rad)*pr-x,-Math.cos(rad)*pr-y);
    if(d<bestD){bestD=d;best=p;}
  }
  const cross=$('polar-cross'),snap=$('polar-snap');
  const minEl=Number(state.schedule?.min_elevation||0);
  const belowTxt=(minEl>0&&el<minEl)?` (below min ${minEl%1?minEl.toFixed(1):minEl.toFixed(0)}°)`:'';
  let txt=`Cursor: Az ${az.toFixed(1)}° · El ${el.toFixed(1)}°${belowTxt}`;
  if(best&&bestD<18){
    const pr=R*(90-Math.max(0,best.el))/90, rad=best.az*Math.PI/180;
    if(cross&&snap){snap.setAttribute('cx',(160+Math.sin(rad)*pr).toFixed(1));snap.setAttribute('cy',(160-Math.cos(rad)*pr).toFixed(1));cross.style.display='';}
    const dop=f0>0?(-f0*best.rr/C_KM_S):0;
    txt+=`\nPass @ ${fmtTsPlain(best.t)}\n  Az ${best.az.toFixed(1)}° · El ${best.el.toFixed(1)}°`+(f0>0?`\n  Doppler ${(dop>=0?'+':'')}${(dop/1000).toFixed(2)} kHz`:'');
  }else if(cross){cross.style.display='none';}
  showTip(ev.clientX,ev.clientY,txt);
};
$('polar-svg').onmouseleave=function(){hideTip();const c=$('polar-cross');if(c)c.style.display='none';};

function drawFft(hoverPx=null){
  const cv=$('fft-cv');if(!cv)return;
  const dpr=window.devicePixelRatio||1;
  const rect=cv.getBoundingClientRect();
  const W=Math.max(200,Math.floor(rect.width)), H=Math.max(120,Math.floor(rect.height));
  if(cv.width!==Math.floor(W*dpr)||cv.height!==Math.floor(H*dpr)){cv.width=Math.floor(W*dpr);cv.height=Math.floor(H*dpr);}
  const ctx=cv.getContext('2d');
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.fillStyle='#090c11';ctx.fillRect(0,0,W,H);

  const d=fftData||{};
  const bins=Array.isArray(d.bins)?d.bins:[];
  const dv=getDesiredView();
  const fullCenter=dv.fullCenter, fullBw=dv.fullBw, f0=dv.f0;
  const viewCenter=dv.centerHz, viewBw=dv.bwHz;
  const viewStart=viewCenter-viewBw/2, viewEnd=viewCenter+viewBw/2;
  const bStart=Number.isFinite(d.view_start_hz)?d.view_start_hz:(fullCenter-fullBw/2);
  const bEnd=Number.isFinite(d.view_end_hz)?d.view_end_hz:(fullCenter+fullBw/2);
  const padL=W<440?40:46,padR=10,padT=12,padB=20,pw=Math.max(40,W-padL-padR);
  const showWf=(wfWinSec>0&&H>=180);
  const innerH=H-padT-padB;
  const specH=showWf?Math.floor((innerH-4)*0.48):innerH;
  const wfTop=showWf?(padT+specH+4):0;
  const wfH=showWf?(H-padB-wfTop):0;
  const nowSec=(d.server_time||(state?.server_time)||((Date.now()+srvOffsetMs)/1000));
  const yTicks=specH<120?3:(specH<170?4:6);
  const xTicks=pw<360?4:(pw<560?6:8);
  const sMin=Number.isFinite(d.scale_min)?d.scale_min:-120;
  const sMax=Number.isFinite(d.scale_max)?d.scale_max:0;
  const xOfF=f=>viewBw>0?(padL+((f-viewStart)/viewBw)*pw):(padL+pw/2);
  const yOfDb=db=>padT+specH*(1-Math.max(0,Math.min(1,(db-sMin)/(sMax-sMin||1))));
  const yOfT=t=>wfTop+((nowSec-t)/wfWinSec)*wfH;
  const wfCurves=showWf?getWaterfallCurves(nowSec-wfWinSec,nowSec):[];
  lastFftMeta={centerHz:viewCenter,bwHz:viewBw,targetHz:f0,specH,wfTop,wfH,nowSec,padL,padT,padB,pw,wfCurves};

  ctx.strokeStyle='#1f2837';ctx.lineWidth=1;ctx.font=(W<420?'10':'11')+'px ui-monospace,monospace';ctx.fillStyle='#7e8ba3';
  for(let g=0;g<=yTicks;g++){
    const db=sMin+(sMax-sMin)*(g/yTicks),y=yOfDb(db);
    ctx.beginPath();ctx.moveTo(padL,y);ctx.lineTo(W-padR,y);ctx.stroke();
    ctx.fillText(Math.round(db)+(W<440?'':' dB'),4,y+4);
  }
  if(viewBw>0&&viewCenter>0){
    const lblW=W<420?44:54;
    const dec=viewBw<60000?5:(viewBw<300000?4:3);
    for(let i=0;i<=xTicks;i++){
      const f=viewStart+(viewBw*i/xTicks),x=xOfF(f);
      ctx.beginPath();ctx.moveTo(x,padT);ctx.lineTo(x,padT+specH);ctx.stroke();
      const lbl=(f/1e6).toFixed(dec);
      ctx.fillText(lbl,Math.max(padL,Math.min(W-padR-lblW,x-lblW/2)),H-5);
    }
  }
  if(f0>0&&viewBw>0){
    const db=dopplerBandHz(f0);
    const x1=Math.max(padL,xOfF(f0+db.dfLow)), x2=Math.min(W-padR,xOfF(f0+db.dfHigh));
    if(x2>x1){
      ctx.fillStyle='rgba(251,146,60,0.16)';ctx.fillRect(x1,padT,x2-x1,specH);
      ctx.strokeStyle='rgba(251,146,60,0.65)';ctx.setLineDash([4,3]);
      ctx.beginPath();ctx.moveTo(x1,padT);ctx.lineTo(x1,padT+specH);ctx.moveTo(x2,padT);ctx.lineTo(x2,padT+specH);ctx.stroke();
      ctx.setLineDash([]);
    }
    const xt=xOfF(f0);
    if(xt>=padL&&xt<=W-padR){
      ctx.strokeStyle='#fbbf24';ctx.lineWidth=1.5;ctx.setLineDash([5,3]);
      ctx.beginPath();ctx.moveTo(xt,padT);ctx.lineTo(xt,padT+specH);ctx.stroke();
      ctx.setLineDash([]);
      const nLbl=W<420?fmtMhz(f0):('Nominal '+fmtMhz(f0));
      ctx.fillStyle='#fbbf24';ctx.fillText(nLbl,Math.max(padL+2,Math.min(W-padR-(W<420?54:112),xt+4)),padT+12);
    }
    const ot=state?.object_tracker||{};
    if(ot.sat_range_rate!=null&&((ot.sat_current_pos?.el||0)>0||(!ot.next_event_is_aos&&ot.next_los_time>(state.server_time||0)))){
      const fLive=f0*(1-ot.sat_range_rate/C_KM_S), xl=xOfF(fLive);
      if(xl>=padL&&xl<=W-padR){
        ctx.strokeStyle='#38d399';ctx.lineWidth=2;
        ctx.beginPath();ctx.moveTo(xl,padT);ctx.lineTo(xl,padT+specH);ctx.stroke();
        const dLbl=W<420?('D '+fmtMhz(fLive)):('Doppler '+fmtMhz(fLive));
        ctx.fillStyle='#38d399';ctx.fillText(dLbl,Math.max(padL+2,Math.min(W-padR-(W<420?66:118),xl+4)),padT+25);
      }
    }
  }
  for(const v of (d.vfos||[])){
    const xv=xOfF(v.freq_hz);
    if(xv>=padL&&xv<=W-padR){
      ctx.strokeStyle='#ef4444';ctx.lineWidth=1.5;
      ctx.beginPath();ctx.moveTo(xv,padT);ctx.lineTo(xv,padT+specH);ctx.stroke();
      ctx.fillStyle='#ef4444';ctx.fillText('VFO',Math.min(W-35,xv+3),padT+specH-6);
    }
  }
  const trace=(arr,arrStart,arrEnd,col,lw)=>{
    if(!arr||!arr.length||arrEnd<=arrStart||viewBw<=0)return;
    ctx.strokeStyle=col;ctx.lineWidth=lw;ctx.beginPath();
    let started=false;
    const span=arrEnd-arrStart;
    for(let i=0;i<arr.length;i++){
      const f=arrStart+((i+0.5)/arr.length)*span;
      if(f<viewStart||f>viewEnd)continue;
      const x=xOfF(f), y=yOfDb(arr[i]);
      if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);
    }
    ctx.stroke();
  };
  if(showPeak&&peakBins)trace(peakBins,peakStartHz,peakEndHz,'rgba(245,158,11,0.55)',1.2);
  trace(bins,bStart,bEnd,'#4cc9f0',1.6);

  if(bins.length===0){
    ctx.fillStyle='#8e9ab0';ctx.font='13px system-ui,sans-serif';
    ctx.fillText(d.sdr_started===false?'SDR is waiting for next pass (stop_sdr_when_idle)':'Waiting for FFT frames...',padL+16,padT+specH/2);
  }

  if(showWf&&wfH>16){
    ctx.strokeStyle='#2b3446';ctx.lineWidth=1;
    ctx.beginPath();ctx.moveTo(padL,padT+specH+2);ctx.lineTo(W-padR,padT+specH+2);ctx.stroke();
    const curWfKey=`${pw}x${wfH}_${Math.round(viewStart)}_${Math.round(viewEnd)}_${wfWinSec}_${Math.round(nowSec)}`;
    if(wfDirty||curWfKey!==wfKey){
      rebuildWaterfallCanvas(pw,wfH,viewStart,viewEnd,nowSec);
      wfKey=curWfKey;
    }
    ctx.drawImage(wfCanvas,padL,wfTop);
    const tStep=wfWinSec<=120?30:(wfWinSec<=300?60:120);
    ctx.font=(W<420?'9':'10')+'px ui-monospace,monospace';
    ctx.fillStyle='#7e8ba3';ctx.strokeStyle='rgba(255,255,255,0.08)';ctx.lineWidth=1;
    for(let age=0;age<=wfWinSec;age+=tStep){
      const y=wfTop+(age/wfWinSec)*wfH;
      if(age>0&&age<wfWinSec){
        ctx.beginPath();ctx.moveTo(padL,y);ctx.lineTo(W-padR,y);ctx.stroke();
      }
      const lbl=age===0?'0s':(age<60?`-${age}s`:`-${Math.round(age/60)}m`);
      const ly=Math.max(wfTop+9,Math.min(wfTop+wfH-2,y+3));
      ctx.fillText(lbl,4,ly);
    }
    ctx.save();
    ctx.beginPath();ctx.rect(padL,wfTop,pw,wfH);ctx.clip();
    if(f0>0&&viewBw>0){
      const xt=xOfF(f0);
      if(xt>=padL&&xt<=W-padR){
        ctx.strokeStyle='rgba(251,191,36,0.45)';ctx.lineWidth=1;ctx.setLineDash([4,4]);
        ctx.beginPath();ctx.moveTo(xt,wfTop);ctx.lineTo(xt,wfTop+wfH);ctx.stroke();
        ctx.setLineDash([]);
      }
    }
    for(const cvInfo of wfCurves){
      const tStart=Math.max(nowSec-wfWinSec,cvInfo.aos);
      const tEnd=Math.min(nowSec,cvInfo.los);
      if(tEnd<=tStart)continue;
      const samples=[];
      const rrS=interpRangeRate(cvInfo.pts,tStart);
      if(rrS!=null)samples.push({t:tStart,rr:rrS});
      for(const pt of cvInfo.pts){
        if(pt.t>tStart&&pt.t<tEnd)samples.push({t:pt.t,rr:pt.rr});
      }
      const rrE=interpRangeRate(cvInfo.pts,tEnd);
      if(rrE!=null)samples.push({t:tEnd,rr:rrE});
      if(samples.length<2)continue;
      const drawPath=()=>{
        ctx.beginPath();
        samples.forEach((sp,idx)=>{
          const fD=cvInfo.f0*(1-sp.rr/C_KM_S);
          const x=xOfF(fD),y=yOfT(sp.t);
          if(idx===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
        });
        ctx.stroke();
      };
      ctx.lineCap='round';ctx.lineJoin='round';
      ctx.strokeStyle='rgba(9,12,17,0.78)';ctx.lineWidth=3.5;ctx.setLineDash([]);
      drawPath();
      ctx.strokeStyle=cvInfo.primary?'rgba(56,211,153,0.92)':'rgba(147,197,253,0.75)';
      ctx.lineWidth=1.8;ctx.setLineDash([5,4]);
      drawPath();
      ctx.setLineDash([]);
      const mark=(tMark,lbl,col)=>{
        if(tMark<tStart||tMark>tEnd)return;
        const rrM=interpRangeRate(cvInfo.pts,tMark);
        if(rrM==null)return;
        const x=xOfF(cvInfo.f0*(1-rrM/C_KM_S)),y=yOfT(tMark);
        if(x<padL||x>W-padR)return;
        ctx.fillStyle=col;ctx.beginPath();ctx.arc(x,y,3,0,Math.PI*2);ctx.fill();
        ctx.font='10px ui-monospace,monospace';
        ctx.fillText(lbl,Math.max(padL+2,Math.min(W-padR-28,x+5)),Math.max(wfTop+10,Math.min(wfTop+wfH-3,y+3)));
      };
      if(cvInfo.aos>=nowSec-wfWinSec&&cvInfo.aos<=nowSec)mark(cvInfo.aos,'AOS','#38d399');
      if(cvInfo.los>=nowSec-wfWinSec&&cvInfo.los<=nowSec)mark(cvInfo.los,'LOS','#ef4444');
      let tcaPt=cvInfo.pts[0];
      for(const pt of cvInfo.pts){if(pt.el>tcaPt.el)tcaPt=pt;}
      if(tcaPt&&tcaPt.t>=tStart&&tcaPt.t<=tEnd)mark(tcaPt.t,'TCA','#fbbf24');
    }
    ctx.restore();
    ctx.strokeStyle='#2b3446';ctx.lineWidth=1;
    ctx.strokeRect(padL,wfTop,pw,wfH);
  }

  if(hoverPx&&hoverPx.x>=padL&&hoverPx.x<=W-padR&&hoverPx.y>=padT&&hoverPx.y<=H-padB){
    ctx.strokeStyle='rgba(255,255,255,0.45)';ctx.lineWidth=1;ctx.setLineDash([3,3]);
    ctx.beginPath();ctx.moveTo(hoverPx.x,padT);ctx.lineTo(hoverPx.x,H-padB);ctx.moveTo(padL,hoverPx.y);ctx.lineTo(W-padR,hoverPx.y);ctx.stroke();
    ctx.setLineDash([]);
  }
  if($('fft-legend')){
    const parts=[`<span class="lg-i"><span class="lg-sw" style="background:#4cc9f0"></span>Live FFT</span>`];
    if(showPeak)parts.push(`<span class="lg-i"><span class="lg-sw" style="background:#f59e0b"></span>Peak Hold</span>`);
    if(d.fft_size>0&&fullBw>0){
      const kLbl=d.fft_size>=1024?(Math.round(d.fft_size/1024)+'k'):String(d.fft_size);
      parts.push(`<span class="lg-i"><span class="sub-muted">FFT ${kLbl} (${(fullBw/d.fft_size).toFixed(0)} Hz/bin)</span></span>`);
    }
    if(f0>0){
      const db=dopplerBandHz(f0);
      parts.push(`<span class="lg-i"><span class="lg-sw" style="background:#fbbf24"></span>Target ${fmtMhz(f0)} MHz</span>`);
      parts.push(`<span class="lg-i"><span class="lg-sw" style="background:rgba(251,146,60,.6)"></span>Doppler ${(db.dfLow/1000).toFixed(1)}..+${(db.dfHigh/1000).toFixed(1)} kHz</span>`);
      parts.push(`<span class="lg-i"><span class="lg-sw" style="background:#38d399"></span>${showWf?'Doppler curve':'Live Doppler'}</span>`);
    }
    $('fft-legend').innerHTML=parts.join('');
  }
}

$('fft-cv').onmousemove=function(ev){
  const r=this.getBoundingClientRect();
  const px=ev.clientX-r.left, py=ev.clientY-r.top;
  drawFft({x:px,y:py});
  const W=r.width,H=r.height,padL=lastFftMeta.padL||(W<440?40:46),padR=10,padT=12,padB=20,pw=W-padL-padR;
  if(px<padL||px>W-padR||py<padT||py>H-padB||lastFftMeta.bwHz<=0){hideTip();return;}
  const d=fftData||{};
  const f=(lastFftMeta.centerHz-lastFftMeta.bwHz/2)+((px-padL)/pw)*lastFftMeta.bwHz;
  const dfTxt=lastFftMeta.targetHz>0?`\nΔf target: ${((f-lastFftMeta.targetHz)>=0?'+':'')}${((f-lastFftMeta.targetHz)/1000).toFixed(2)} kHz`:'';
  if(lastFftMeta.wfH>0&&py>=lastFftMeta.wfTop&&py<=lastFftMeta.wfTop+lastFftMeta.wfH){
    const tRow=lastFftMeta.nowSec-((py-lastFftMeta.wfTop)/lastFftMeta.wfH)*wfWinSec;
    let predTxt='';
    for(const cvInfo of (lastFftMeta.wfCurves||[])){
      if(tRow>=cvInfo.aos&&tRow<=cvInfo.los){
        const rr=interpRangeRate(cvInfo.pts,tRow);
        if(rr!=null){
          const dop=-cvInfo.f0*rr/C_KM_S;
          const off=f-(cvInfo.f0+dop);
          predTxt=`\nPred Doppler: ${(dop>=0?'+':'')}${(dop/1000).toFixed(2)} kHz (Δ ${(off>=0?'+':'')}${(off/1000).toFixed(2)} kHz)`;
          break;
        }
      }
    }
    showTip(ev.clientX,ev.clientY,`Freq: ${(f/1e6).toFixed(5)} MHz${dfTxt}\nTime: ${fmtTsPlain(tRow)} (-${fmtDur(Math.max(0,lastFftMeta.nowSec-tRow))})${predTxt}`);
    return;
  }
  const specH=lastFftMeta.specH||(H-padT-padB);
  const sMin=Number.isFinite(d.scale_min)?d.scale_min:-120, sMax=Number.isFinite(d.scale_max)?d.scale_max:0;
  const curDb=sMax-((py-padT)/specH)*(sMax-sMin);
  let binTxt='';
  const bStart=Number.isFinite(d.view_start_hz)?d.view_start_hz:(d.center_hz-d.bandwidth_hz/2);
  const bEnd=Number.isFinite(d.view_end_hz)?d.view_end_hz:(d.center_hz+d.bandwidth_hz/2);
  if(Array.isArray(d.bins)&&d.bins.length&&bEnd>bStart){
    const idx=Math.floor(((f-bStart)/(bEnd-bStart))*d.bins.length);
    if(idx>=0&&idx<d.bins.length)binTxt=`\nBin Level: ${d.bins[idx].toFixed(1)} dB`;
  }
  showTip(ev.clientX,ev.clientY,`Freq: ${(f/1e6).toFixed(5)} MHz${dfTxt}\nCursor: ${curDb.toFixed(1)} dB${binTxt}`);
};
$('fft-cv').onmouseleave=function(){hideTip();drawFft(null);};
)SD_HTML_SCRIPT2")
                + std::string(R"SD_HTML_SCRIPT3(
function renderTimeline(){
  const svg=$('tl-svg');if(!svg||!state)return;
  const sch=state.schedule||{}, passes=sch.passes||[], tracked=sch.tracked||[];
  const nowSec=state.server_time||(Date.now()/1000);
  const sats=[]; const seen=new Set();
  tracked.forEach(t=>{if(!seen.has(t.norad)){seen.add(t.norad);sats.push({norad:t.norad,name:t.name});}});
  passes.forEach(p=>{if(!seen.has(p.norad)){seen.add(p.norad);sats.push({norad:p.norad,name:p.name});}});
  const rowH=34,maxBarH=rowH-6,topH=22,padL=140,padR=16,W=900,pw=W-padL-padR,H=topH+Math.max(1,sats.length)*rowH+10;
  svg.setAttribute('viewBox',`0 0 ${W} ${H}`);
  let h=`<rect x="0" y="0" width="${W}" height="${H}" fill="#090c11" rx="6"/>`;
  const stepSec=tlWinSec>86400?14400:(tlWinSec>43200?7200:3600);
  const firstTick=Math.ceil(nowSec/stepSec)*stepSec;
  for(let t=firstTick;t<=nowSec+tlWinSec;t+=stepSec){
    const x=padL+((t-nowSec)/tlWinSec)*pw;
    const dt=new Date(t*1000), utc=(tzMode==='utc');
    const hr=utc?dt.getUTCHours():dt.getHours();
    const isMid=(hr===0);
    const lbl=(isMid&&tlWinSec>43200)?`${pad2((utc?dt.getUTCMonth():dt.getMonth())+1)}-${pad2(utc?dt.getUTCDate():dt.getDate())}`:(pad2(hr)+':00');
    h+=`<line x1="${x.toFixed(1)}" y1="${topH}" x2="${x.toFixed(1)}" y2="${H-4}" stroke="${isMid?'#2d3a4f':'#1c2432'}"/>`;
    h+=`<text x="${x.toFixed(1)}" y="15" fill="${isMid?'#b5c3d9':'#7e8ba3'}" font-size="11" font-weight="${isMid?'700':'400'}" text-anchor="middle">${lbl}</text>`;
  }
  h+=`<line x1="${padL}" y1="${topH}" x2="${padL}" y2="${H-4}" stroke="#ef4444" stroke-width="1.5"/>`;
  sats.forEach((s,idx)=>{
    const y=topH+idx*rowH;
    const midY=y+rowH-3-maxBarH/2;
    const col=satColor(s.norad);
    h+=`<line x1="0" y1="${y}" x2="${W}" y2="${y}" stroke="#192130"/>`;
    h+=`<line x1="${padL}" y1="${midY.toFixed(1)}" x2="${W-padR}" y2="${midY.toFixed(1)}" stroke="#161d29" stroke-dasharray="2 3"/>`;
    h+=`<text x="8" y="${(y+rowH/2+4).toFixed(1)}" fill="${col}" font-size="11.5" font-weight="600">${s.name.slice(0,16)}</text>`;
    passes.filter(p=>p.norad===s.norad).forEach(p=>{
      const x1=Math.max(padL,padL+((p.aos_time-nowSec)/tlWinSec)*pw);
      const x2=Math.min(W-padR,padL+((p.los_time-nowSec)/tlWinSec)*pw);
      if(x2<=padL||x1>=W-padR)return;
      const bw=Math.max(4,x2-x1), key=passKey(p);
      const el=Math.max(0,Math.min(90,Number(p.max_elevation)||0));
      const bh=Math.max(4,(el/90)*maxBarH);
      const by=(y+rowH-3)-bh;
      const isSel=(selectedPassKey===key), isHov=(hoverPassKey===key), defSel=(p.selected||p.active);
      const strk=isSel?'#4cc9f0':(isHov?'#93c5fd':(defSel?'#fff':'none'));
      const sw=isSel?2.5:(isHov?2:(defSel?1.5:0));
      h+=`<rect class="tl-pass" data-k="${key}" data-sel="${defSel?1:0}" x="${x1.toFixed(1)}" y="${by.toFixed(1)}" width="${bw.toFixed(1)}" height="${bh.toFixed(1)}" rx="3" fill="${col}" fill-opacity="${defSel||isSel?'.85':'.45'}" stroke="${strk}" stroke-width="${sw}"/>`;
    });
  });
  svg.innerHTML=h;
  svg.querySelectorAll('.tl-pass').forEach(el=>{
    const p=passes.find(x=>passKey(x)===el.dataset.k);
    if(!p)return;
    el.onclick=()=>selectPass(el.dataset.k,true);
    el.onmouseenter=()=>{hoverPassKey=el.dataset.k;syncHoverClasses();};
    el.onmousemove=ev=>{
      const fStr=p.frequencies?.length?p.frequencies.map(f=>fmtMhz(f)+' MHz').join(', '):'';
      const hint=isLivePass(p)?'Click to show Live Sky Track':'Click to preview & highlight';
      showTip(ev.clientX,ev.clientY,`${p.name} (#${p.norad})\nAOS: ${fmtTsPlain(p.aos_time)}\nLOS: ${fmtTsPlain(p.los_time)}\nDur: ${fmtDur(p.duration)} · Max El: ${p.max_elevation.toFixed(1)}°${fStr?'\nFreq: '+fStr:''}\n${hint}`);
    };
    el.onmouseleave=()=>{hideTip();hoverPassKey='';syncHoverClasses();};
  });
}

function renderPassTable(){
  const tb=$('pass-tbody'), pc=$('pass-count');
  if(!tb||!state)return;
  const sch=state.schedule||{}, passes=sch.passes||[], pastPasses=sch.past_passes||[];
  const nowSec=state.server_time||(Date.now()/1000);
  const mel=Number(sch.min_elevation||0), melStr=mel%1?mel.toFixed(1):mel.toFixed(0);
  if(pc)pc.textContent=`${passes.length} upcoming`+(pastPasses.length?` · ${pastPasses.length} past`:'')+` · Min El ${melStr}°`;
  const hasAct=passes.some(p=>p.active);
  const firstSel=passes.find(p=>p.selected);
  const firstSelKey=firstSel?passKey(firstSel):'';
  let html='';
  const addRow=(p,idx,isPast)=>{
    const key=passKey(p);
    const col=satColor(p.norad);
    let badge='<span class="pill">Queued</span>';
    if(isPast)badge='<span class="pill">PAST</span>';
    else if(p.active)badge='<span class="pill aos">ACTIVE</span>';
    else if(!hasAct&&p.selected&&key===firstSelKey)badge='<span class="pill live">NEXT</span>';
    else if(p.selected)badge='<span class="pill live">FUTURE</span>';
    else if(sch.engaged)badge='<span class="pill">Overlap</span>';
    const cd=isPast?(fmtDur(Math.max(0,nowSec-p.los_time))+' ago'):(p.active?('LOS '+fmtDur(Math.max(0,p.los_time-nowSec))):fmtDur(Math.max(0,p.aos_time-nowSec)));
    const freq=p.frequencies?.length?p.frequencies.map(fmtMhz).join(', ')+' MHz':'--';
    const cls=`pass-row${isPast?' past':''}${!isPast&&p.active?' act':''}${selectedPassKey===key?' hl':''}${hoverPassKey===key?' hov':''}`;
    html+=`<tr class="${cls}" data-k="${key}">`
      +`<td><span class="lg-sw" style="background:${isPast?'#6d7c94':col};margin-right:6px"></span>${p.name} <span class="sub-muted">#${p.norad}</span></td>`
      +`<td>${badge}</td>`
      +`<td class="num">${cd}</td>`
      +`<td>${fmtTs(p.aos_time)}</td>`
      +`<td>${fmtTs(p.los_time)}</td>`
      +`<td class="num">${fmtDur(p.duration)}</td>`
      +`<td class="num">${p.max_elevation.toFixed(1)}°</td>`
      +`<td class="num">${freq}</td></tr>`;
  };
  pastPasses.forEach((p,idx)=>addRow(p,idx,true));
  passes.forEach((p,idx)=>addRow(p,idx,false));
  if(!html)html='<tr><td colspan="8" class="sub-muted" style="text-align:center;padding:14px">No upcoming or recent passes above min elevation</td></tr>';
  tb.innerHTML=html;
  tb.querySelectorAll('.pass-row').forEach(tr=>{
    tr.onclick=()=>selectPass(tr.dataset.k,false);
    tr.onmouseenter=()=>{hoverPassKey=tr.dataset.k;syncHoverClasses();};
    tr.onmouseleave=()=>{if(hoverPassKey===tr.dataset.k){hoverPassKey='';syncHoverClasses();}};
  });
}

if($('polar-preview-clear'))$('polar-preview-clear').onclick=()=>{selectedPassKey='';renderPolar();renderTimeline();renderPassTable();};

function syncPrefButtons(){
  document.querySelectorAll('[data-span]').forEach(x=>x.classList.toggle('on',x.dataset.span===spanMode));
  document.querySelectorAll('[data-wf]').forEach(x=>x.classList.toggle('on',Number(x.dataset.wf)===wfWinSec));
  document.querySelectorAll('[data-win]').forEach(x=>x.classList.toggle('on',Number(x.dataset.win)===tlWinSec));
  if($('fft-peak'))$('fft-peak').classList.toggle('on',showPeak);
  if($('tz-utc'))$('tz-utc').classList.toggle('on',tzMode==='utc');
  if($('tz-loc'))$('tz-loc').classList.toggle('on',tzMode==='local');
}
syncPrefButtons();

$('tz-utc').onclick=()=>{tzMode='utc';tzInitialized=true;syncPrefButtons();savePrefs();updateClock();renderStatus();};
$('tz-loc').onclick=()=>{tzMode='local';tzInitialized=true;syncPrefButtons();savePrefs();updateClock();renderStatus();};
document.querySelectorAll('[data-span]').forEach(b=>b.onclick=()=>{
  spanMode=(b.dataset.span==='doppler')?'doppler':'0';
  syncPrefButtons();savePrefs();
  wfFloorDb=null;wfHistory=[];wfDirty=true;drawFft(null);
  pollFft();fetchWaterfall();
});
document.querySelectorAll('[data-wf]').forEach(b=>b.onclick=()=>{
  wfWinSec=[0,120,300,600].includes(Number(b.dataset.wf))?Number(b.dataset.wf):120;
  syncPrefButtons();savePrefs();
  wfDirty=true;drawFft(null);
  if(wfWinSec>0)fetchWaterfall();
});
$('fft-peak').onclick=()=>{
  showPeak=!showPeak;syncPrefButtons();savePrefs();
  if(!showPeak){peakBins=null;peakStartHz=0;peakEndHz=0;}
  else if(fftData?.bins){
    peakBins=fftData.bins.slice();
    peakStartHz=Number.isFinite(fftData.view_start_hz)?fftData.view_start_hz:(fftData.center_hz-fftData.bandwidth_hz/2);
    peakEndHz=Number.isFinite(fftData.view_end_hz)?fftData.view_end_hz:(fftData.center_hz+fftData.bandwidth_hz/2);
  }
  drawFft(null);
};
document.querySelectorAll('[data-win]').forEach(b=>b.onclick=()=>{
  tlWinSec=[43200,86400,172800].includes(Number(b.dataset.win))?Number(b.dataset.win):43200;
  syncPrefButtons();savePrefs();renderTimeline();
});

let wfFetching=false;
async function fetchWaterfall(){
  if(wfFetching||wfWinSec<=0||(state&&!state.fft_enabled))return;
  const reqMode=(spanMode==='doppler')?'doppler':'full';
  wfFetching=true;
  try{
    const r=await fetch(`/api/waterfall?mode=${reqMode}&win=${wfWinSec}`,{cache:'no-store'});
    if(!r.ok)return;
    const buf=await r.arrayBuffer();
    if(buf.byteLength<16)return;
    const dv=new DataView(buf);
    const magic=dv.getUint32(0,true);
    if(magic!==0x57464231)return;
    const count=dv.getUint32(4,true);
    const nBins=dv.getUint32(8,true);
    const rowBytes=24+nBins*2;
    if(nBins===0||buf.byteLength<16+count*rowBytes)return;
    // Discard stale response if user switched span mode mid-flight
    if(((spanMode==='doppler')?'doppler':'full')!==reqMode)return;
    const rows=[];
    let off=16;
    for(let i=0;i<count;i++){
      const t=dv.getFloat64(off,true);
      const fStart=dv.getFloat64(off+8,true);
      const fEnd=dv.getFloat64(off+16,true);
      const bins=new Int16Array(buf,off+24,nBins).slice();
      rows.push({t,fStart,fEnd,bins});
      off+=rowBytes;
    }
    wfHistory=rows;
    if(rows.length){
      const newest=rows[rows.length-1].bins;
      const vals=Array.from(newest,v=>v*0.1).filter(Number.isFinite);
      if(vals.length){
        vals.sort((a,b)=>a-b);
        wfFloorDb=vals[Math.floor(vals.length*0.25)];
      }
    }
    wfDirty=true;
    drawFft(null);
  }catch(_){}
  finally{wfFetching=false;}
}

async function pollApi(){
  try{
    const r=await fetch('/api',{cache:'no-store'});
    if(!r.ok)return;
    const j=await r.json();
    state=j;
    if(j.server_time)srvOffsetMs=j.server_time*1000-Date.now();
    if(!tzInitialized&&j.schedule&&typeof j.schedule.use_localtime==='boolean'){
      tzInitialized=true;
      if(j.schedule.use_localtime){tzMode='local';$('tz-loc').classList.add('on');$('tz-utc').classList.remove('on');}
    }
    renderStatus();
    drawFft(null);
  }catch(_){}
}
async function pollFft(){
  if(document.hidden||(state&&!state.fft_enabled))return;
  try{
    const v=getDesiredView();
    const url=(v.reqSpanHz>0&&v.centerHz>0)?`/api/fft?center=${Math.round(v.centerHz)}&span=${Math.round(v.reqSpanHz)}`:'/api/fft';
    const r=await fetch(url,{cache:'no-store'});
    if(!r.ok)return;
    const j=await r.json();
    fftData=j;
    if(Array.isArray(j.bins)&&j.bins.length){
      const bStart=Number.isFinite(j.view_start_hz)?j.view_start_hz:(j.center_hz-j.bandwidth_hz/2);
      const bEnd=Number.isFinite(j.view_end_hz)?j.view_end_hz:(j.center_hz+j.bandwidth_hz/2);
      if(!peakBins||peakBins.length!==j.bins.length||Math.abs(peakStartHz-bStart)>1||Math.abs(peakEndHz-bEnd)>1){
        peakBins=j.bins.slice();peakStartHz=bStart;peakEndHz=bEnd;
      }else if(showPeak){
        for(let i=0;i<j.bins.length;i++)if(j.bins[i]>peakBins[i])peakBins[i]=j.bins[i];
      }
      if(j.sdr_started!==false&&bEnd>bStart){
        const tSec=Math.floor(j.server_time||((Date.now()+srvOffsetMs)/1000));
        const n=j.bins.length;
        const last=wfHistory.length?wfHistory[wfHistory.length-1]:null;
        const needHeal=(wfWinSec>0&&(!last||(tSec-last.t)>2));
        if(last&&last.t===tSec&&last.bins.length===n&&Math.abs(last.fStart-bStart)<2&&Math.abs(last.fEnd-bEnd)<2){
          for(let i=0;i<n;i++){
            const q=Math.round(j.bins[i]*10);
            if(q>last.bins[i])last.bins[i]=q;
          }
        }else{
          const arr=new Int16Array(n);
          for(let i=0;i<n;i++)arr[i]=Math.round(j.bins[i]*10);
          wfHistory.push({t:tSec,fStart:bStart,fEnd:bEnd,bins:arr});
          const cutoff=tSec-WF_MAX_SEC;
          while(wfHistory.length&&wfHistory[0].t<cutoff)wfHistory.shift();
        }
        const finite=j.bins.filter(Number.isFinite);
        if(finite.length){
          finite.sort((a,b)=>a-b);
          const p25=finite[Math.floor(finite.length*0.25)];
          wfFloorDb=(wfFloorDb==null||!Number.isFinite(wfFloorDb))?p25:(wfFloorDb*0.85+p25*0.15);
        }
        wfDirty=true;
        if(needHeal)fetchWaterfall();
      }
    }
    drawFft(null);
  }catch(_){}
}
let wakeLock=null;
async function reqWakeLock(){
  try{if('wakeLock' in navigator&&!wakeLock)wakeLock=await navigator.wakeLock.request('screen');}catch(_){}
}
async function relWakeLock(){
  try{if(wakeLock){await wakeLock.release();wakeLock=null;}}catch(_){}
}
function setTrackMode(on){
  const active=Boolean(on);
  document.body.classList.toggle('track-mode',active);
  const tb=$('track-toggle');
  if(tb){tb.classList.toggle('on',active);tb.textContent=active?'Exit':'Track';}
  if(active)reqWakeLock();else relWakeLock();
  requestAnimationFrame(()=>drawFft(null));
}
if($('track-toggle'))$('track-toggle').onclick=()=>setTrackMode(!document.body.classList.contains('track-mode'));
if($('track-exit'))$('track-exit').onclick=()=>setTrackMode(false);
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&document.body.classList.contains('track-mode'))setTrackMode(false);});
document.addEventListener('visibilitychange',()=>{
  if(!document.hidden){
    if(document.body.classList.contains('track-mode'))reqWakeLock();
    if(wfWinSec>0)fetchWaterfall();
  }
});
window.addEventListener('focus',()=>{if(wfWinSec>0)fetchWaterfall();});
if(typeof ResizeObserver==='function'&&$('fft-cv')){new ResizeObserver(()=>drawFft(null)).observe($('fft-cv'));}
window.addEventListener('resize',()=>{updateClock();drawFft(null);});
if(location.search.includes('track=1')||location.hash==='#track')setTrackMode(true);
pollApi().then(()=>{pollFft();fetchWaterfall();});
setInterval(pollApi,1000);
setInterval(pollFft,500);
setInterval(updateClock,250);
})();
</script></body></html>)SD_HTML_SCRIPT3");
            }
            else
            {
                return "Error 404";
            }
        };
        logger->info("Start webserver on %s", http_addr.c_str());
        webserver::start(http_addr);
    }
}

void AutoTrackApp::stop_webserver()
{
    if (d_settings.contains("http_server"))
        webserver::stop();
}

void AutoTrackApp::web_heartbeat()
{
    if (!fft || !fft_plot)
        return;

    double now = satdump::getTime();
    auto ti = object_tracker.getTimingInfo();

    bool has_vfos = false;
    {
        std::lock_guard<std::mutex> lk(vfos_mtx);
        has_vfos = !vfo_list.empty();
    }
    bool busy = is_processing || is_recording || has_vfos;

    bool in_active_pass = busy || (ti.next_aos_time > 0.0 && ti.next_los_time > 0.0 && now >= ti.next_aos_time && now <= ti.next_los_time);
    bool in_prerecord = (!in_active_pass && ti.next_aos_time > 0.0 && now >= ti.next_aos_time - WF_PRERECORD_SEC && now < ti.next_aos_time);
    bool in_post_los = (last_pass_los_time > 0.0 && now <= last_pass_los_time + WF_POST_LOS_SEC);
    bool in_pass_window = in_active_pass || in_prerecord || in_post_los;

    if (in_prerecord && !busy)
    {
        if (!is_started)
        {
            if (next_target_freq_hz > 0)
                frequency_hz = next_target_freq_hz;
            start_device();
            if (is_started)
            {
                prerecord_started_sdr = true;
                logger->info("Waterfall prerecord: started SDR at %.4f MHz for upcoming pass", frequency_hz / 1e6);
            }
        }
        else if (next_target_freq_hz > 0 && frequency_hz != next_target_freq_hz)
        {
            set_frequency(next_target_freq_hz);
            logger->info("Waterfall prerecord: pre-tuned SDR to %.4f MHz for upcoming pass", next_target_freq_hz / 1e6);
        }
    }
    else if (prerecord_started_sdr && !in_pass_window && !busy)
    {
        prerecord_started_sdr = false;
        if (auto_scheduler.getAutoTrackCfg().stop_sdr_when_idle)
        {
            stop_device();
            logger->info("Waterfall prerecord: stopped idle SDR");
        }
    }

    {
        std::lock_guard<std::mutex> lock(wf_mtx);
        wf_full_center_hz = (double)frequency_hz;
        wf_full_bw_hz = (double)(source_ptr ? source_ptr->get_samplerate() : current_samplerate);
        double f0 = (next_target_freq_hz > 0) ? (double)next_target_freq_hz : wf_full_center_hz;
        double rr_min = ti.min_range_rate;
        double rr_max = ti.max_range_rate;
        if (rr_min == 0.0 && rr_max == 0.0 && f0 > 0.0)
        {
            rr_min = -7.6;
            rr_max = 7.6;
        }
        double df_low = -f0 * rr_max / 299792.458;
        double df_high = -f0 * rr_min / 299792.458;
        double max_shift = std::max({std::abs(df_low), std::abs(df_high), (df_high - df_low) * 0.5});
        double dop_span = std::max(4000.0, std::round(4.0 * max_shift));
        if (wf_full_bw_hz > 0.0 && dop_span > wf_full_bw_hz)
            dop_span = wf_full_bw_hz;
        wf_dop_center_hz = f0;
        wf_dop_span_hz = dop_span;
    }

    bool web_active = (web_last_fft_access > 0 && (time(nullptr) - web_last_fft_access) <= 10);
    bool want_fft = is_started;

    if (want_fft && !web_fft_is_enabled)
    {
        splitter->set_enabled("fft", true);
        web_fft_is_enabled = true;
        logger->trace("Enabling FFT (web=%d pass=%d)", (int)web_active, (int)in_pass_window);
    }
    else if (!want_fft && web_fft_is_enabled)
    {
        splitter->set_enabled("fft", false);
        web_fft_is_enabled = false;
        logger->trace("Shutting down FFT");
    }
}
