#include "common/geodetic/geodetic_coordinates.h"
#include "common/tracking/tle.h"
#include "common/utils.h"
#include "init.h"
#include "logger.h"
#include "object_tracker.h"
#include "utils/time.h"
#include <cfloat>

namespace satdump
{
    void ObjectTracker::backend_run()
    {
        while (backend_should_run)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));

            if (!has_tle)
                continue;

            general_mutex.lock();

            double current_time = getTime() + tracking_time_offset;

            if (tracking_mode == TRACKING_HORIZONS)
            {
                if (current_time > last_horizons_fetch_time + 3600)
                {
                    loadHorizons(current_time);
                    updateNextPass(current_time);
                    backend_needs_update = false;
                }

                if (horizons_data.size() > 0)
                {
                    //    size_t iter = 0;
                    //    for (size_t i = 0; i < horizons_data.size(); i++)
                    //        if (horizons_data[i].timestamp < current_time)
                    //            iter = i;

                    if (next_los_time > 0 && current_time > next_los_time)
                        updateNextPass(current_time);

                    horizons_interpolate(current_time, &sat_current_pos.az, &sat_current_pos.el);
                }
            }
            else if (tracking_mode == TRACKING_SATELLITE)
            {
                if (satellite_object != nullptr)
                {
                    predict_orbit(satellite_object, &satellite_orbit, predict_to_julian_double(current_time));
                    predict_observe_orbit(satellite_observer_station, &satellite_orbit, &satellite_observation_pos);

                    if (next_los_time > 0 && current_time > next_los_time)
                        updateNextPass(current_time);

                    sat_current_pos.az = satellite_observation_pos.azimuth * RAD_TO_DEG;
                    sat_current_pos.el = satellite_observation_pos.elevation * RAD_TO_DEG;
                }
            }

            // Update
            if (backend_needs_update)
            {
                logger->trace("Updating elements...");

                if (tracking_mode == TRACKING_HORIZONS)
                {
                    loadHorizons(current_time);
                    updateNextPass(current_time);
                }
                else if (tracking_mode == TRACKING_SATELLITE)
                {
                    if (satellite_object != nullptr)
                    {
                        predict_destroy_orbital_elements(satellite_object);
                        satellite_object = nullptr;
                    }

                    auto &reg = db_keplers->all_;
                    std::optional<TLE> resolved_tle;
                    if (current_satellite_norad > 0)
                    {
                        for (int i = 0; i < (int)reg.size(); i++)
                        {
                            if (reg[i].norad == current_satellite_norad)
                            {
                                current_satellite_id = i;
                                current_satellite_name = reg[i].name;
                                resolved_tle = reg[i];
                                break;
                            }
                        }
                        if (!resolved_tle.has_value())
                        {
                            resolved_tle = db_keplers->get_from_norad(current_satellite_norad);
                            if (resolved_tle.has_value())
                                current_satellite_name = resolved_tle->name;
                        }
                    }
                    else if (current_satellite_id >= 0 && current_satellite_id < (int)reg.size())
                    {
                        resolved_tle = reg[current_satellite_id];
                        current_satellite_norad = resolved_tle->norad;
                        current_satellite_name = resolved_tle->name;
                    }

                    if (resolved_tle.has_value())
                    {
                        satellite_object = predict_parse_tle(resolved_tle->line1.c_str(), resolved_tle->line2.c_str());
                        updateNextPass(current_time);
                    }
                }

                backend_needs_update = false;
            }

            general_mutex.unlock();
        }
    }

    void ObjectTracker::updateNextPass(double current_time)
    {
        upcoming_passes_mtx.lock();
        logger->trace("Update pass trajectory...");

        upcoming_pass_points.clear();
        upcoming_pass_track.clear();
        next_pass_min_range_rate = 0;
        next_pass_max_range_rate = 0;
        next_pass_max_el = 0;
        next_aos_time = 0;
        next_los_time = 0;
        northbound_cross = false;
        southbound_cross = false;

        if (tracking_mode == TRACKING_HORIZONS)
        {
            if (horizons_data.size() == 0)
            {
                upcoming_passes_mtx.unlock();
                return;
            }

            int iter = 0;
            for (int i = 0; i < (int)horizons_data.size(); i++)
                if (horizons_data[i].timestamp < current_time)
                    iter = i;

            if (horizons_data[iter].el > 0) // Already got AOS
            {
                next_aos_time = current_time;

                for (int i = iter - 1; i >= 0; i--) // Attempt to find previous AOS
                {
                    if (horizons_data[i].el <= 0)
                    {
                        next_aos_time = horizons_data[i].timestamp;
                        sat_next_aos_pos.az = horizons_data[i].az;
                        sat_next_aos_pos.el = 0;
                        break;
                    }
                }

                for (int i = iter; i < (int)horizons_data.size(); i++) // Find LOS
                {
                    if (horizons_data[i].el <= 0)
                    {
                        next_los_time = horizons_data[i].timestamp;
                        break;
                    }
                }
            }
            else
            {
                int aos_iter = 0;
                for (int i = iter; i < (int)horizons_data.size(); i++) // Find AOS
                {
                    if (horizons_data[i].el > 0)
                    {
                        next_aos_time = horizons_data[i].timestamp;
                        sat_next_aos_pos.az = horizons_data[i].az;
                        sat_next_aos_pos.el = 0;
                        aos_iter = i;
                        break;
                    }
                }

                if (next_aos_time != 0)
                {
                    for (int i = aos_iter; i < (int)horizons_data.size(); i++) // Find LOS
                    {
                        if (horizons_data[i].el <= 0)
                        {
                            next_los_time = horizons_data[i].timestamp;
                            break;
                        }
                    }
                }
            }

            if (/*is_gui &&*/ next_aos_time != 0 && next_los_time != 0)
            {
                double time_step = abs(next_los_time - next_aos_time) / 50.0;

                for (double ctime = next_aos_time; ctime <= next_los_time; ctime += time_step)
                {
                    int iter = 0;
                    for (int i = 0; i < (int)horizons_data.size(); i++)
                        if (horizons_data[i].timestamp < ctime)
                            iter = i;

                    upcoming_pass_points.push_back({horizons_data[iter].az, horizons_data[iter].el});
                    upcoming_pass_track.push_back({ctime, horizons_data[iter].az, horizons_data[iter].el, 0.0f});
                    if (horizons_data[iter].el > next_pass_max_el)
                        next_pass_max_el = horizons_data[iter].el;
                }
            }
        }
        else if (tracking_mode == TRACKING_SATELLITE)
        {
            if (predict_is_geosynchronous(satellite_object))
            {
                predict_position geo_orbit;
                predict_observation geo_obs;
                predict_orbit(satellite_object, &geo_orbit, predict_to_julian_double(current_time));
                predict_observe_orbit(satellite_observer_station, &geo_orbit, &geo_obs);
                if (min_elevation > 0 && (geo_obs.elevation * RAD_TO_DEG) < min_elevation)
                {
                    next_aos_time = 0;
                    next_los_time = 0;
                    upcoming_passes_mtx.unlock();
                    return;
                }
                next_aos_time = 0;
                next_los_time = DBL_MAX;
                upcoming_passes_mtx.unlock();
                return;
            }

            // Find the next pass whose peak elevation meets min_elevation
            predict_observation next_aos{}, next_los{};
            double search_time = current_time;
            const double search_limit = current_time + 7.0 * 86400.0;
            bool found_pass = false;

            for (int iter = 0; iter < 200 && search_time < search_limit; iter++)
            {
                next_los = predict_next_los(satellite_observer_station, satellite_object, predict_to_julian_double(search_time));
                double cand_los_time = predict_from_julian(next_los.time);
                if (cand_los_time <= search_time - 1.0)
                    break;

                double cand_aos_time = cand_los_time;
                do
                {
                    next_aos = predict_next_aos(satellite_observer_station, satellite_object, predict_to_julian_double(cand_aos_time));
                    cand_aos_time -= 10;
                } while (predict_from_julian(next_aos.time) >= cand_los_time);

                cand_los_time = predict_from_julian(next_los.time);
                cand_aos_time = predict_from_julian(next_aos.time);

                float cand_max_el = 0;
                predict_position cand_orbit;
                predict_observation cand_obs;
                double cand_step = std::abs(cand_los_time - cand_aos_time) / 50.0;
                if (cand_step > 0.1)
                {
                    for (double ctime = cand_aos_time; ctime <= cand_los_time; ctime += cand_step)
                    {
                        predict_orbit(satellite_object, &cand_orbit, predict_to_julian_double(ctime));
                        predict_observe_orbit(satellite_observer_station, &cand_orbit, &cand_obs);
                        float el_deg = float(cand_obs.elevation * RAD_TO_DEG);
                        if (el_deg > cand_max_el)
                            cand_max_el = el_deg;
                    }
                }

                if (min_elevation <= 0 || cand_max_el >= min_elevation)
                {
                    next_aos_time = cand_aos_time;
                    next_los_time = cand_los_time;
                    found_pass = true;
                    break;
                }

                search_time = cand_los_time + 1.0;
            }

            if (!found_pass)
            {
                next_aos_time = 0;
                next_los_time = 0;
                upcoming_passes_mtx.unlock();
                return;
            }

            sat_next_aos_pos.az = next_aos.azimuth * RAD_TO_DEG;
            sat_next_aos_pos.el = 0;
            sat_next_los_pos.az = next_los.azimuth * RAD_TO_DEG;
            sat_next_los_pos.el = next_los.elevation * RAD_TO_DEG;

            if (meridian_flip_correction)
            {
                // Determine pass direction
                predict_position satellite_orbit2;
                predict_observation observation_pos_cur;
                predict_observation observation_pos_prev;
                double currTime = next_aos_time;
                predict_orbit(satellite_object, &satellite_orbit2, predict_to_julian_double(currTime));
                predict_observe_orbit(satellite_observer_station, &satellite_orbit2, &observation_pos_prev);
                currTime += 1.0;
                do
                {
                    predict_orbit(satellite_object, &satellite_orbit2, predict_to_julian_double(currTime));
                    predict_observe_orbit(satellite_observer_station, &satellite_orbit2, &observation_pos_cur);

                    if (std::abs(observation_pos_prev.azimuth - observation_pos_cur.azimuth) > (180 * DEG_TO_RAD))
                    {
                        if (next_los.azimuth > (90 * DEG_TO_RAD) && next_los.azimuth < (270 * DEG_TO_RAD))
                            southbound_cross = true;
                        else
                            northbound_cross = true;
                    }
                    currTime += 1.0;
                    observation_pos_prev = observation_pos_cur;
                } while (next_los_time > currTime);
            }

            if (true) //(is_gui)
            {
                // Calculate a few points during the pass
                predict_position satellite_orbit2;
                predict_observation observation_pos2;

                double time_step = abs(next_los_time - next_aos_time) / 50.0;
                bool first_pt = true;

                if (time_step > 0.1)
                {
                    for (double ctime = next_aos_time; ctime <= next_los_time; ctime += time_step)
                    {
                        predict_orbit(satellite_object, &satellite_orbit2, predict_to_julian_double(ctime));
                        predict_observe_orbit(satellite_observer_station, &satellite_orbit2, &observation_pos2);
                        float az_deg = float(observation_pos2.azimuth * RAD_TO_DEG);
                        float el_deg = float(observation_pos2.elevation * RAD_TO_DEG);
                        float rr = float(observation_pos2.range_rate);
                        upcoming_pass_points.push_back({az_deg, el_deg});
                        upcoming_pass_track.push_back({ctime, az_deg, el_deg, rr});
                        if (el_deg > next_pass_max_el)
                            next_pass_max_el = el_deg;
                        if (first_pt)
                        {
                            next_pass_min_range_rate = rr;
                            next_pass_max_range_rate = rr;
                            first_pt = false;
                        }
                        else
                        {
                            if (rr < next_pass_min_range_rate)
                                next_pass_min_range_rate = rr;
                            if (rr > next_pass_max_range_rate)
                                next_pass_max_range_rate = rr;
                        }
                    }
                }
            }
        }

        upcoming_passes_mtx.unlock();
    }
} // namespace satdump
