#include "autotrack.h"
#include "init.h"
#include "logger.h"
#include "common/utils.h"
#include "utils/time.h"

AutoTrackApp::AutoTrackApp(nlohmann::json settings, nlohmann::json parameters, std::string output_folder)
    : d_settings(settings), d_parameters(parameters), d_output_folder(output_folder)
{
    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// Initial settings parsing
    ///////////////////////////////////////////////////////////////////////////////////

    uint64_t samplerate;
    uint64_t initial_frequency;
    std::string handler_id;
    std::string hdl_dev_id;

    try
    {
        samplerate = parameters["samplerate"].get<uint64_t>();
        initial_frequency = parameters["initial_frequency"].get<uint64_t>();
        handler_id = parameters["source"].get<std::string>();
        if (parameters.contains("source_id"))
            hdl_dev_id = parameters["source_id"].get<std::string>();
    }
    catch (std::exception &e)
    {
        logger->error("Error parsing arguments! %s", e.what());
        exit(1);
    }

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// SDR Search
    ///////////////////////////////////////////////////////////////////////////////////

    dsp::registerAllSources();
    std::vector<dsp::SourceDescriptor> source_tr = dsp::getAllAvailableSources();

    for (dsp::SourceDescriptor src : source_tr)
        logger->debug("Device " + src.name);

    // Try to find it and check it's usable
    bool src_found = false;
    for (dsp::SourceDescriptor src : source_tr)
    {
        if (handler_id == src.source_type)
        {
            if (parameters.contains("source_id"))
            {
                if (hdl_dev_id == src.unique_id)
                {
                    selected_src = src;
                    src_found = true;
                }
            }
            else
            {
                selected_src = src;
                src_found = true;
            }
        }
    }

    if (!src_found)
    {
        logger->error("Could not find a handler for source type : %s!", handler_id.c_str());
        exit(1);
    }

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// SDR Open & Init, Main DSP Setup
    ///////////////////////////////////////////////////////////////////////////////////

    // SDR
    source_ptr = getSourceFromDescriptor(selected_src);
    source_ptr->open();

    set_frequency(initial_frequency);
    next_target_freq_hz = initial_frequency;

    source_ptr->set_samplerate(samplerate);
    source_ptr->set_settings(parameters);

    // Splitter
    splitter = std::make_unique<dsp::SplitterBlock>(source_ptr->output_stream);
    splitter->set_main_enabled(false);
    splitter->add_output("record");
    splitter->add_output("live");

    // Optional FFT
    if (parameters.contains("fft_enable") && parameters["fft_enable"])
    {
        if (parameters.contains("fft_size"))
            fft_size = parameters["fft_size"].get<int>();
        if (parameters.contains("fft_rate"))
            fft_rate = parameters["fft_rate"].get<int>();
        if (parameters.contains("fft_min"))
            fft_min = parameters["fft_min"].get<int>();
        if (parameters.contains("fft_max"))
            fft_max = parameters["fft_max"].get<int>();

        if (parameters.contains("fft_avgn"))
            fft_avgn = parameters["fft_avgn"].get<float>();

        active_fft_size = fft_size;
        active_fft_rate = fft_rate;
        active_fft_avgn = fft_avgn;

        splitter->add_output("fft");
        fft = std::make_unique<dsp::FFTPanBlock>(splitter->get_output("fft"));
        fft_plot = std::make_unique<satdump::widgets::FFTPlot>(nullptr, 1, fft_min, fft_max, 40);
        configure_fft_settings(samplerate);
        fft_plot->frequency = initial_frequency;
        fft->on_fft = [this](float *buf) { record_waterfall_frame(buf); };
        logger->critical("FFT GOOD!");
        fft->start();
    }

    file_sink = std::make_shared<dsp::FileSinkBlock>(splitter->get_output("record"));
    file_sink->start();

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// Tracking modules init
    ///////////////////////////////////////////////////////////////////////////////////

    double qth_lon = settings["qth"]["lon"];
    double qth_lat = settings["qth"]["lat"];
    double qth_alt = settings["qth"]["alt"];

    logger->trace("Using QTH %f %f Alt %f", qth_lon, qth_lat, qth_alt);

    // Init Obj Tracker & scheduler
    object_tracker.setQTH(qth_lon, qth_lat, qth_alt);
    auto_scheduler.setQTH(qth_lon, qth_lat, qth_alt);

    // Other config for the tracker and scheduler
    std::vector<satdump::TrackedObject> enabled_satellites = settings["tracked_objects"];
    nlohmann::json rotator_algo_cfg;
    if (settings["tracking"].contains("rotator_algo"))
        rotator_algo_cfg = settings["tracking"]["rotator_algo"];

    auto_scheduler.setTracked(enabled_satellites);
    object_tracker.setRotatorConfig(rotator_algo_cfg);
    auto autotrack_cfg = getValueOrDefault<satdump::AutoTrackCfg>(settings["tracking"]["autotrack_cfg"], satdump::AutoTrackCfg());
    auto_scheduler.setAutoTrackCfg(autotrack_cfg);
    object_tracker.setMinElevation(autotrack_cfg.autotrack_min_elevation);
    logger->info("Autotrack minimum elevation: %.1f deg", autotrack_cfg.autotrack_min_elevation);

    setup_schedular_callbacks();

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// Optional source start
    ///////////////////////////////////////////////////////////////////////////////////

    if (!auto_scheduler.getAutoTrackCfg().stop_sdr_when_idle)
        start_device();

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// Rotator Setup & Start autotrack
    ///////////////////////////////////////////////////////////////////////////////////

    rotator_handler = std::make_shared<rotator::RotctlHandler>();

    if (settings["tracking"].contains("rotator_type"))
    {
        auto options = rotator::getRotatorHandlerOptions();
        for (auto &opt : options)
            if (opt.name == settings["tracking"]["rotator_type"].get<std::string>())
                rotator_handler = opt.construct();
    }

    if (rotator_handler)
    {
        try
        {
            rotator_handler->set_settings(settings["tracking"]["rotator_cfg"]);
        }
        catch (std::exception &)
        {
        }

        rotator_handler->connect();
        // rotator_handler->set_pos(0, 0);
        object_tracker.setRotator(rotator_handler);
        // object_tracker.setRotatorReqPos(0, 0);
        object_tracker.setRotatorEngaged(true);
        object_tracker.setRotatorTracking(true);
    }

    // Finally, start
    auto_scheduler.start();
    auto_scheduler.setEngaged(true, satdump::getTime());

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// WebServer
    ///////////////////////////////////////////////////////////////////////////////////

    setup_webserver();

    ///////////////////////////////////////////////////////////////////////////////////
    ///////////////// Experimental - Net Forward
    ///////////////////////////////////////////////////////////////////////////////////

    if (parameters.contains("net_fwd_address") && parameters.contains("net_fwd_port"))
    {
        std::string mode = "udp";
        if (parameters.contains("net_fwd_mode"))
            mode = parameters["net_fwd_mode"];
        std::string address = parameters["net_fwd_address"];
        int port = parameters["net_fwd_port"];
        splitter->add_output("net_fwd");
        udp_sink = std::make_shared<dsp::NetSinkBlock>(splitter->get_output("net_fwd"), mode, (char *)address.c_str(), port);
        udp_sink->start();
        splitter->set_enabled("net_fwd", true);
    }
}

AutoTrackApp::~AutoTrackApp()
{
    stop_webserver();

retry_vfo:
    for (auto &vfo : vfo_list)
    {
        del_vfo(vfo.id);
        goto retry_vfo;
    }

    stop_processing();
    stop_device();
    source_ptr->close();
    splitter->input_stream = std::make_shared<dsp::stream<complex_t>>();
    splitter->stop();
    if (fft)
        fft->stop();
    if (file_sink)
        file_sink->stop();

    // Experimental
    if (udp_sink)
        udp_sink->stop();
}

void AutoTrackApp::configure_fft_settings(uint64_t samplerate)
{
    std::lock_guard<std::mutex> lock(fft_cfg_mtx);
    if (!fft || !fft_plot || samplerate == 0)
        return;

    int max_allowed = std::min(65536, dsp::STREAM_BUFFER_SIZE);
    int target_size = std::min(max_allowed, std::max(fft_size, 65536));
    int max_unpadded_rate = std::max(2, (int)(samplerate / (uint64_t)target_size));
    int target_rate = std::max(1, std::min({fft_rate, 6, max_unpadded_rate}));
    float target_avgn = std::max(1.0f, std::min(fft_avgn, 3.0f));

    if (wf_fft_size != target_size || active_fft_rate != target_rate || std::fabs(active_fft_avgn - target_avgn) > 0.01f)
    {
        if (target_size < active_fft_size)
        {
            fft_plot->set_size(target_size);
            fft->set_fft_settings(target_size, samplerate, target_rate);
        }
        else
        {
            fft->set_fft_settings(target_size, samplerate, target_rate);
            fft_plot->set_size(target_size);
        }
        fft_plot->set_ptr(fft->output_stream->writeBuf);
        fft->avg_num = target_avgn;
        active_fft_size = target_size;
        active_fft_rate = target_rate;
        active_fft_avgn = target_avgn;
        logger->info("Waterfall FFT configured: size=%d rate=%d Hz avg=%.1f (%.1f Hz/bin)",
                     target_size, target_rate, target_avgn, (double)samplerate / (double)target_size);
    }
    fft_plot->bandwidth = samplerate;

    std::lock_guard<std::mutex> wlk(wf_mtx);
    wf_fft_size = target_size;
    wf_full_center_hz = (double)frequency_hz;
    wf_full_bw_hz = (double)samplerate;
    if (wf_dop_center_hz <= 0.0)
        wf_dop_center_hz = (double)(next_target_freq_hz > 0 ? next_target_freq_hz : frequency_hz);
}

void AutoTrackApp::record_waterfall_frame(const float *raw_bins)
{
    std::lock_guard<std::mutex> lock(wf_mtx);
    if (!is_started || raw_bins == nullptr || wf_fft_size <= 0 || wf_full_bw_hz <= 0.0 || wf_full_center_hz <= 0.0)
        return;

    int64_t t_sec = (int64_t)std::floor(satdump::getTime());
    double f_start = wf_full_center_hz - wf_full_bw_hz * 0.5;
    double f_end = wf_full_center_hz + wf_full_bw_hz * 0.5;

    auto append_slice = [&](std::deque<WaterfallRow> &buf, double req_center, double req_span)
    {
        int bin_start = 0;
        int bin_end = wf_fft_size;
        if (req_span > 0.0)
        {
            double c = (req_center > 0.0) ? req_center : wf_full_center_hz;
            double w0 = std::max(f_start, c - req_span * 0.5);
            double w1 = std::min(f_end, c + req_span * 0.5);
            if (w1 <= w0)
                return;
            bin_start = std::clamp((int)std::floor(((w0 - f_start) / wf_full_bw_hz) * wf_fft_size), 0, wf_fft_size - 1);
            bin_end = std::clamp((int)std::ceil(((w1 - f_start) / wf_full_bw_hz) * wf_fft_size), bin_start + 1, wf_fft_size);
        }

        double view_start = f_start + ((double)bin_start / (double)wf_fft_size) * wf_full_bw_hz;
        double view_end = f_start + ((double)bin_end / (double)wf_fft_size) * wf_full_bw_hz;
        int slice_len = bin_end - bin_start;
        if (slice_len <= 0)
            return;

        std::array<int16_t, WF_BINS> row_bins{};
        if (slice_len <= WF_BINS)
        {
            for (int i = 0; i < WF_BINS; i++)
            {
                int k = std::clamp(bin_start + (int)std::floor(((i + 0.5) / (double)WF_BINS) * slice_len), bin_start, bin_end - 1);
                float val = raw_bins[k];
                float db = std::isfinite(val) ? val : fft_min;
                row_bins[i] = (int16_t)std::clamp((int)std::lround(db * 10.0f), -32000, 32000);
            }
        }
        else
        {
            double step = (double)slice_len / (double)WF_BINS;
            for (int i = 0; i < WF_BINS; i++)
            {
                int k0 = bin_start + (int)std::floor(i * step);
                int k1 = bin_start + (int)std::floor((i + 1) * step);
                if (k1 <= k0)
                    k1 = k0 + 1;
                if (k1 > bin_end)
                    k1 = bin_end;
                float mx = fft_min;
                bool any = false;
                for (int k = k0; k < k1; k++)
                {
                    float val = raw_bins[k];
                    if (std::isfinite(val) && (!any || val > mx))
                    {
                        mx = val;
                        any = true;
                    }
                }
                row_bins[i] = (int16_t)std::clamp((int)std::lround(mx * 10.0f), -32000, 32000);
            }
        }

        if (!buf.empty() && buf.back().t == t_sec &&
            std::abs(buf.back().f_start - view_start) < 2.0 &&
            std::abs(buf.back().f_end - view_end) < 2.0)
        {
            auto &dst = buf.back().bins;
            for (int i = 0; i < WF_BINS; i++)
                if (row_bins[i] > dst[i])
                    dst[i] = row_bins[i];
        }
        else
        {
            WaterfallRow row;
            row.t = t_sec;
            row.f_start = view_start;
            row.f_end = view_end;
            row.bins = row_bins;
            buf.push_back(std::move(row));
            while (!buf.empty() && (buf.front().t < t_sec - WF_MAX_SECONDS || buf.size() > (size_t)(WF_MAX_SECONDS + 5)))
                buf.pop_front();
        }
    };

    append_slice(wf_full, 0.0, 0.0);
    append_slice(wf_doppler, wf_dop_center_hz, wf_dop_span_hz);
}

std::vector<uint8_t> AutoTrackApp::serialize_waterfall(bool doppler_mode, int window_sec)
{
    int win = std::clamp(window_sec, 1, WF_MAX_SECONDS);
    int64_t cutoff = (int64_t)std::floor(satdump::getTime()) - win;

    std::lock_guard<std::mutex> lock(wf_mtx);
    const auto &buf = doppler_mode ? wf_doppler : wf_full;

    uint32_t count = 0;
    for (const auto &row : buf)
        if (row.t >= cutoff)
            count++;

    const size_t row_bytes = sizeof(double) * 3 + sizeof(int16_t) * WF_BINS;
    std::vector<uint8_t> out(16 + count * row_bytes);
    uint32_t hdr[4] = {0x57464231u, count, (uint32_t)WF_BINS, 0u};
    memcpy(out.data(), hdr, sizeof(hdr));

    size_t off = 16;
    for (const auto &row : buf)
    {
        if (row.t < cutoff)
            continue;
        double meta[3] = {(double)row.t, row.f_start, row.f_end};
        memcpy(out.data() + off, meta, sizeof(meta));
        off += sizeof(meta);
        memcpy(out.data() + off, row.bins.data(), sizeof(int16_t) * WF_BINS);
        off += sizeof(int16_t) * WF_BINS;
    }
    return out;
}

void AutoTrackApp::setup_schedular_callbacks()
{
    auto_scheduler.eng_callback = [this](satdump::AutoTrackCfg autotrack_cfg, satdump::SatellitePass, satdump::TrackedObject obj)
    {
        // logger->critical(obj.norad);
        if (!obj.downlinks.empty())
            next_target_freq_hz = obj.downlinks[0].frequency;
        object_tracker.setMinElevation(std::max(autotrack_cfg.autotrack_min_elevation, obj.min_elevation));
        object_tracker.setObject(object_tracker.TRACKING_SATELLITE, obj.norad, obj.name);
    };

    auto_scheduler.aos_callback = [this](satdump::AutoTrackCfg autotrack_cfg, satdump::SatellitePass, satdump::TrackedObject obj)
    {
        prerecord_started_sdr = false;
        if (!obj.downlinks.empty())
            next_target_freq_hz = obj.downlinks[0].frequency;
        object_tracker.setMinElevation(std::max(autotrack_cfg.autotrack_min_elevation, obj.min_elevation));
        object_tracker.setObject(object_tracker.TRACKING_SATELLITE, obj.norad, obj.name);

        if (autotrack_cfg.multi_mode || obj.downlinks.size() > 1)
        {
            for (auto &dl : obj.downlinks)
            {
                if (dl.live || dl.record)
                    if (!is_started)
                        start_device();

                if (dl.live)
                {
                    std::string id = std::to_string(obj.norad) + "_" + std::to_string(dl.frequency) + "_live";
                    std::string name = obj.name;
                    if (name.empty())
                    {
                        auto tle = satdump::db_keplers->get_from_norad(obj.norad);
                        name = tle.has_value() ? tle->name : std::to_string(obj.norad);
                    }
                    name += " - " + format_notated(dl.frequency, "Hz");
                    add_vfo_live(id, name, dl.frequency, dl.pipeline_selector->selected_pipeline, dl.pipeline_selector->getParameters(), obj.norad);
                }

                if (dl.record)
                {
                    std::string id = std::to_string(obj.norad) + "_" + std::to_string(dl.frequency) + "_record";
                    std::string name = obj.name;
                    if (name.empty())
                    {
                        auto tle = satdump::db_keplers->get_from_norad(obj.norad);
                        name = tle.has_value() ? tle->name : std::to_string(obj.norad);
                    }
                    name += " - " + format_notated(dl.frequency, "Hz");
                    add_vfo_reco(id, name, dl.frequency, dl.baseband_format, dl.baseband_decimation);
                }
            }
        }
        else
        {
            if (obj.downlinks[0].live)
                stop_processing();
            if (obj.downlinks[0].record)
                stop_recording();

            if (obj.downlinks[0].live || obj.downlinks[0].record)
            {
                frequency_hz = obj.downlinks[0].frequency;
                if (is_started)
                    set_frequency(frequency_hz);
                else
                    start_device();

                // Catch situations where source could not start
                if (!is_started)
                {
                    logger->error("Could not start recorder/processor since the source could not be started!");
                    return;
                }
            }

            if (obj.downlinks[0].live)
            {
                active_norad = obj.norad;
                pipeline_params = obj.downlinks[0].pipeline_selector->getParameters();
                selected_pipeline = obj.downlinks[0].pipeline_selector->selected_pipeline;
                start_processing();
            }

            if (obj.downlinks[0].record)
            {
                file_sink->set_output_sample_type(obj.downlinks[0].baseband_format);
                start_recording();
            }
        }
    };

    auto_scheduler.los_callback = [this](satdump::AutoTrackCfg autotrack_cfg, satdump::SatellitePass, satdump::TrackedObject obj)
    {
        last_pass_los_time = satdump::getTime();
        if (autotrack_cfg.multi_mode || obj.downlinks.size() > 1)
        {
            for (auto &dl : obj.downlinks)
            {
                if (dl.live)
                {
                    std::string id = std::to_string(obj.norad) + "_" + std::to_string(dl.frequency) + "_live";
                    del_vfo(id);
                }

                if (dl.record)
                {
                    std::string id = std::to_string(obj.norad) + "_" + std::to_string(dl.frequency) + "_record";
                    del_vfo(id);
                }

                if (dl.live || dl.record)
                    if (is_started && vfo_list.size() == 0 && autotrack_cfg.stop_sdr_when_idle)
                        stop_device();
            }
        }
        else
        {
            if (obj.downlinks[0].record)
                stop_recording();
            if (obj.downlinks[0].live)
                stop_processing();
            if (autotrack_cfg.stop_sdr_when_idle)
                stop_device();
        }
    };
}
