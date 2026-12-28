#include "scheduler.h"
#include "common/utils.h"
#include "core/plugin.h"
#include "init.h"
#include "logger.h"
#include "utils/time.h"
#include <cmath>

namespace satdump
{
    AutoTrackScheduler::AutoTrackScheduler()
    {
        auto &tle_registry = db_keplers->all_;
        if (tle_registry.size() > 0)
            has_tle = true;

        for (auto &tle : tle_registry)
            satoptions.push_back(tle.name);

        // Updates on registry updates
        eventBus->register_handler<TLEsUpdatedEvent>(
            [this](TLEsUpdatedEvent)
            {
                upcoming_satellite_passes_mtx.lock();

                auto &tle_registry = db_keplers->all_;
                if (tle_registry.size() > 0)
                    has_tle = true;

                satoptions.clear();
                for (auto &tle : tle_registry)
                    satoptions.push_back(tle.name);

                upcoming_satellite_passes_mtx.unlock();
            });
    }

    AutoTrackScheduler::~AutoTrackScheduler()
    {
        if (backend_should_run)
        {
            backend_should_run = false;
            if (backend_thread.joinable())
                backend_thread.join();
        }
    }

    void AutoTrackScheduler::processAutotrack(double curr_time)
    {
        if (autotrack_engaged)
        {
            upcoming_satellite_passes_mtx.lock();

            if (autotrack_cfg.multi_mode)
            {
                bool update = false;

                for (int i = 0; i < (int)upcoming_satellite_passes_sel.size(); i++)
                {
                    auto &pass = upcoming_satellite_passes_sel[i];
                    if (curr_time > pass.aos_time)
                    {
                        if (vfo_mode_norads_vis.count(pass.norad) == 0)
                        {
                            vfo_mode_norads_vis.insert({pass.norad, pass});

                            logger->critical("AOS!!!!!!!!!!!!!! %d", pass.norad);
                            eventBus->fire_event<events::TrackingSchedulerAOSEvent>({upcoming_satellite_passes_sel[0]});
                            TrackedObject obj;
                            for (auto &v : enabled_satellites)
                                if (v.norad == pass.norad)
                                    obj = v;
                            aos_callback(autotrack_cfg, pass, obj);
                        }
                    }
                }

            recheck:
                for (auto &p : vfo_mode_norads_vis)
                {
                    if (curr_time > p.second.los_time)
                    {
                        logger->critical("LOS!!!!!!!!!!!!!! %d ", p.first);
                        eventBus->fire_event<events::TrackingSchedulerLOSEvent>({upcoming_satellite_passes_sel[0]});
                        TrackedObject obj;
                        for (auto &v : enabled_satellites)
                            if (v.norad == p.first)
                                obj = v;
                        los_callback(autotrack_cfg, p.second, obj);

                        vfo_mode_norads_vis.erase(p.first);
                        update = true;
                        goto recheck;
                    }
                }

                if (update)
                {
                    updateAutotrackPasses(curr_time);
                    if (upcoming_satellite_passes_sel.size() > 0)
                    {
                        TrackedObject obj;
                        for (auto &v : enabled_satellites)
                            if (v.norad == upcoming_satellite_passes_sel[0].norad)
                                obj = v;
                        eng_callback(autotrack_cfg, upcoming_satellite_passes_sel[0], obj);
                    }
                }
            }
            else
            {
                if (upcoming_satellite_passes_sel.size() > 0)
                {
                    if (!autotrack_pass_has_started && curr_time > upcoming_satellite_passes_sel[0].aos_time)
                    {
                        logger->critical("AOS!!!!!!!!!!!!!! %d", upcoming_satellite_passes_sel[0].norad);
                        eventBus->fire_event<events::TrackingSchedulerAOSEvent>({upcoming_satellite_passes_sel[0]});
                        TrackedObject obj;
                        for (auto &v : enabled_satellites)
                            if (v.norad == upcoming_satellite_passes_sel[0].norad)
                                obj = v;
                        aos_callback(autotrack_cfg, upcoming_satellite_passes_sel[0], obj);
                        autotrack_pass_has_started = true;
                    }
                }

                if (upcoming_satellite_passes_sel.size() > 0 && curr_time > upcoming_satellite_passes_sel[0].los_time)
                {
                    if (autotrack_pass_has_started)
                    {
                        logger->critical("LOS!!!!!!!!!!!!!! %d", upcoming_satellite_passes_sel[0].norad);
                        eventBus->fire_event<events::TrackingSchedulerLOSEvent>({upcoming_satellite_passes_sel[0]});
                        TrackedObject obj;
                        for (auto &v : enabled_satellites)
                            if (v.norad == upcoming_satellite_passes_sel[0].norad)
                                obj = v;
                        los_callback(autotrack_cfg, upcoming_satellite_passes_sel[0], obj);
                    }
                    autotrack_pass_has_started = false;
                    updateAutotrackPasses(curr_time);

                    if (upcoming_satellite_passes_sel.size() > 0)
                    {
                        TrackedObject obj;
                        for (auto &v : enabled_satellites)
                            if (v.norad == upcoming_satellite_passes_sel[0].norad)
                                obj = v;
                        eng_callback(autotrack_cfg, upcoming_satellite_passes_sel[0], obj);
                    }
                }
            }

            upcoming_satellite_passes_mtx.unlock();
        }
    }

    void AutoTrackScheduler::updateAutotrackPasses(double curr_time)
    {
        upcoming_satellite_passes_all.clear();

        for (TrackedObject &obj : enabled_satellites)
        {
#if 0
            if (obj.norad == 41105)
            {
                std::vector<satdump::SatellitePass> dump_passes;
                for (uint64_t ctime = curr_time; ctime < curr_time + 12 * 3600; ctime++)
                {
                    if ((ctime - 9 * 60) % (30 * 60) == 0)
                    {
                        dump_passes.push_back({0, ctime - 600, ctime, 0});
                    }
                }

                auto passes = getPassesForSatellite(41105, curr_time, 0, qth_lon, qth_lat, qth_alt, dump_passes);
                upcoming_satellite_passes_all.insert(upcoming_satellite_passes_all.end(), passes.begin(), passes.end());
            }
            else
#endif
            {
                auto passes = getPassesForSatellite(obj.norad, curr_time, 48 * 3600, qth_lon, qth_lat, qth_alt);
                for (auto &pass : passes)
                    if (pass.max_elevation >= obj.min_elevation)
                        upcoming_satellite_passes_all.push_back(pass);
            }
        }

        upcoming_satellite_passes_all = filterPassesByElevation(upcoming_satellite_passes_all, autotrack_cfg.autotrack_min_elevation, 90); // TODO

        std::sort(upcoming_satellite_passes_all.begin(), upcoming_satellite_passes_all.end(), [](SatellitePass &el1, SatellitePass &el2) { return el1.aos_time < el2.aos_time; });

        upcoming_satellite_passes_sel.clear();

        if (autotrack_cfg.multi_mode)
            upcoming_satellite_passes_sel = upcoming_satellite_passes_all;
        else
            upcoming_satellite_passes_sel = selectPassesForAutotrack(upcoming_satellite_passes_all);

        std::vector<SatellitePass> past_all;
        for (TrackedObject &obj : enabled_satellites)
        {
            auto past = getPassesForSatellite(obj.norad, curr_time - 24 * 3600, 24 * 3600, qth_lon, qth_lat, qth_alt);
            for (auto &pass : past)
                if (pass.los_time < curr_time - 1.0 && pass.max_elevation >= obj.min_elevation)
                    past_all.push_back(std::move(pass));
        }
        past_all = filterPassesByElevation(past_all, autotrack_cfg.autotrack_min_elevation, 90);
        std::sort(past_all.begin(), past_all.end(), [](const SatellitePass &el1, const SatellitePass &el2) { return el1.los_time < el2.los_time; });
        if (past_all.size() > 3)
            past_all.erase(past_all.begin(), past_all.end() - 3);
        recent_past_passes = std::move(past_all);

        // for (auto ppp : upcoming_satellite_passes_sel)
        // logger->debug("Pass of %s at AOS %s LOS %s elevation %.2f",
        //               general_tle_registry->get_from_norad(ppp.norad).value().name.c_str(),
        //               timestamp_to_string(ppp.aos_time).c_str(),
        //               timestamp_to_string(ppp.los_time).c_str(),
        //               ppp.max_elevation);
    }

    void AutoTrackScheduler::setQTH(double qth_lon, double qth_lat, double qth_alt)
    {
        upcoming_satellite_passes_mtx.lock();
        this->qth_lon = qth_lon;
        this->qth_lat = qth_lat;
        this->qth_alt = qth_alt;
        // backend_needs_update = true;
        upcoming_satellite_passes_mtx.unlock();
    }

    void AutoTrackScheduler::setEngaged(bool v, double curr_time)
    {
        upcoming_satellite_passes_mtx.lock();
        autotrack_engaged = v;
        updateAutotrackPasses(curr_time);

        if (autotrack_engaged && upcoming_satellite_passes_sel.size() > 0)
        {
            TrackedObject obj;
            for (auto &v : enabled_satellites)
                if (v.norad == upcoming_satellite_passes_sel[0].norad)
                    obj = v;
            eng_callback(autotrack_cfg, upcoming_satellite_passes_sel[0], obj);
            autotrack_pass_has_started = false;
        }
        else
        {
            autotrack_engaged = false;
        }

        upcoming_satellite_passes_mtx.unlock();
    }

    bool AutoTrackScheduler::getEngaged() { return autotrack_engaged; }

    std::vector<TrackedObject> AutoTrackScheduler::getTracked() { return enabled_satellites; }

    void AutoTrackScheduler::setTracked(std::vector<TrackedObject> tracked)
    {
        upcoming_satellite_passes_mtx.lock();
        enabled_satellites = tracked;
        upcoming_satellite_passes_mtx.unlock();
    }

    void AutoTrackScheduler::start()
    {
        backend_should_run = true;
        backend_thread = std::thread(&AutoTrackScheduler::backend_run, this);
    }

    void AutoTrackScheduler::backend_run()
    {
        while (backend_should_run)
        {
            processAutotrack(getTime());
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    AutoTrackCfg AutoTrackScheduler::getAutoTrackCfg() { return autotrack_cfg; }

    void AutoTrackScheduler::setAutoTrackCfg(AutoTrackCfg v)
    {
        upcoming_satellite_passes_mtx.lock();
        autotrack_cfg = v;
        upcoming_satellite_passes_mtx.unlock();
    }

    std::string AutoTrackScheduler::getObjectName(int norad) const
    {
        for (const auto &obj : enabled_satellites)
            if (obj.norad == norad && !obj.name.empty())
                return obj.name;
        auto tle = db_keplers->get_from_norad(norad);
        return tle.has_value() ? tle->name : ("NORAD " + std::to_string(norad));
    }

    nlohmann::json AutoTrackScheduler::getScheduleData(double curr_time)
    {
        nlohmann::json v;
        upcoming_satellite_passes_mtx.lock();

        v["engaged"] = autotrack_engaged;
        v["multi_mode"] = autotrack_cfg.multi_mode;
        v["min_elevation"] = autotrack_cfg.autotrack_min_elevation;
        v["use_localtime"] = autotrack_cfg.use_localtime;

        nlohmann::json tracked_arr = nlohmann::json::array();
        for (const auto &obj : enabled_satellites)
        {
            nlohmann::json dls = nlohmann::json::array();
            for (const auto &dl : obj.downlinks)
            {
                dls.push_back({
                    {"frequency", dl.frequency},
                    {"record", dl.record},
                    {"live", dl.live},
                    {"pipeline", dl.pipeline_selector ? dl.pipeline_selector->selected_pipeline.id : std::string("")},
                });
            }
            tracked_arr.push_back({
                {"norad", obj.norad},
                {"name", getObjectName(obj.norad)},
                {"min_elevation", obj.min_elevation},
                {"downlinks", dls},
            });
        }
        v["tracked"] = tracked_arr;

        auto is_selected_pass = [&](const SatellitePass &p) -> bool
        {
            for (const auto &sp : upcoming_satellite_passes_sel)
                if (sp.norad == p.norad && std::abs(sp.aos_time - p.aos_time) < 1.0)
                    return true;
            return false;
        };

        auto serialize_pass = [&](const SatellitePass &p, bool is_past) -> nlohmann::json
        {
            nlohmann::json freqs = nlohmann::json::array();
            for (const auto &obj : enabled_satellites)
            {
                if (obj.norad == p.norad)
                {
                    for (const auto &dl : obj.downlinks)
                        freqs.push_back(dl.frequency);
                }
            }
            nlohmann::json pts = nlohmann::json::array();
            for (const auto &pt : p.track)
            {
                pts.push_back({
                    {"t", std::round(pt.time)},
                    {"az", std::round(pt.az * 10.0) / 10.0},
                    {"el", std::round(pt.el * 10.0) / 10.0},
                    {"rr", std::round(pt.range_rate * 100.0) / 100.0},
                });
            }
            bool sel = (!is_past && autotrack_engaged) ? is_selected_pass(p) : false;
            bool active = (!is_past && curr_time >= p.aos_time && curr_time <= p.los_time);
            return {
                {"norad", p.norad},
                {"name", getObjectName(p.norad)},
                {"aos_time", p.aos_time},
                {"los_time", p.los_time},
                {"duration", std::max(0.0, p.los_time - p.aos_time)},
                {"max_elevation", p.max_elevation},
                {"selected", sel},
                {"active", active},
                {"past", is_past},
                {"frequencies", freqs},
                {"points", pts},
            };
        };

        nlohmann::json passes_arr = nlohmann::json::array();
        int limit = std::min((int)upcoming_satellite_passes_all.size(), 160);
        for (int i = 0; i < limit; i++)
            passes_arr.push_back(serialize_pass(upcoming_satellite_passes_all[i], false));
        v["passes"] = passes_arr;

        nlohmann::json past_arr = nlohmann::json::array();
        for (const auto &p : recent_past_passes)
            past_arr.push_back(serialize_pass(p, true));
        v["past_passes"] = past_arr;

        upcoming_satellite_passes_mtx.unlock();
        return v;
    }
} // namespace satdump