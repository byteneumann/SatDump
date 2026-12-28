#include "common/utils.h"
#include "init.h"
#include "object_tracker.h"
#include "utils/time.h"

namespace satdump
{
    ObjectTracker::TrackerTimingInfo ObjectTracker::getTimingInfo()
    {
        std::lock_guard<std::mutex> lock(general_mutex);
        std::lock_guard<std::mutex> pass_lock(upcoming_passes_mtx);
        TrackerTimingInfo info;
        if (tracking_mode == TRACKING_SATELLITE)
            info.norad = current_satellite_norad > 0 ? current_satellite_norad : 0;
        info.next_aos_time = next_aos_time;
        info.next_los_time = next_los_time;
        info.min_range_rate = next_pass_min_range_rate;
        info.max_range_rate = next_pass_max_range_rate;
        return info;
    }

    nlohmann::json ObjectTracker::getStatus()
    {
        std::lock_guard<std::mutex> lock(general_mutex);
        nlohmann::json v;

        std::string obj_name = "None";
        int obj_norad = 0;
        if (tracking_mode == TRACKING_HORIZONS)
        {
            if (current_horizons_id >= 0 && current_horizons_id < (int)horizonsoptions.size())
                obj_name = horizonsoptions[current_horizons_id].second;
        }
        else if (tracking_mode == TRACKING_SATELLITE)
        {
            if (current_satellite_norad > 0)
            {
                obj_norad = current_satellite_norad;
                obj_name = !custom_satellite_name.empty() ? custom_satellite_name : current_satellite_name;
                if (obj_name.empty())
                {
                    auto tle = db_keplers->get_from_norad(current_satellite_norad);
                    if (tle.has_value())
                        obj_name = tle->name;
                    else
                        obj_name = "NORAD " + std::to_string(current_satellite_norad);
                }
            }
            else
            {
                if (!custom_satellite_name.empty())
                    obj_name = custom_satellite_name;
                else if (current_satellite_id >= 0 && current_satellite_id < (int)satoptions.size())
                    obj_name = satoptions[current_satellite_id];
                if (current_satellite_id >= 0 && current_satellite_id < (int)db_keplers->all_.size())
                    obj_norad = db_keplers->all_[current_satellite_id].norad;
            }
        }
        v["object_name"] = obj_name;
        v["object_norad"] = obj_norad;
        v["sat_current_pos"] = sat_current_pos;

        if (tracking_mode == TRACKING_SATELLITE && satellite_object != nullptr)
        {
            v["sat_azimuth_rate"] = satellite_observation_pos.azimuth_rate * RAD_TO_DEG;
            v["sat_elevation_rate"] = satellite_observation_pos.elevation_rate * RAD_TO_DEG;
            v["sat_current_range"] = satellite_observation_pos.range;
            v["sat_range_rate"] = satellite_observation_pos.range_rate;
        }

        v["next_aos_time"] = next_aos_time;
        v["next_los_time"] = next_los_time;

        double timeOffset = 0, ctime = getTime();
        bool is_aos = true;
        if (next_aos_time > 0 || next_los_time > 0)
        {
            is_aos = next_aos_time > ctime;
            timeOffset = is_aos ? (next_aos_time - ctime) : (next_los_time - ctime);
        }

        v["current_time"] = ctime;
        v["next_event_in"] = timeOffset;
        v["next_event_is_aos"] = is_aos;
        v["next_pass_min_range_rate"] = next_pass_min_range_rate;
        v["next_pass_max_range_rate"] = next_pass_max_range_rate;
        v["next_pass_max_el"] = next_pass_max_el;

        v["rotator_connected"] = bool(rotator_handler && rotator_handler->is_connected());
        v["rotator_engaged"] = rotator_engaged;
        v["rotator_tracking"] = rotator_tracking;
        v["rot_current_pos"] = rot_current_pos;
        v["rot_current_req_pos"] = rot_current_req_pos;

        return v;
    }

    nlohmann::json ObjectTracker::getPolarPlotData()
    {
        nlohmann::json v;
        nlohmann::json pts = nlohmann::json::array();
        upcoming_passes_mtx.lock();
        for (const auto &pt : upcoming_pass_track)
            pts.push_back({{"t", pt.time}, {"az", pt.az}, {"el", pt.el}, {"rr", pt.range_rate}});
        v["aos_pos"] = sat_next_aos_pos;
        v["los_pos"] = sat_next_los_pos;
        upcoming_passes_mtx.unlock();
        v["points"] = pts;
        return v;
    }

    image::Image ObjectTracker::getPolarPlotImg(int plot_size)
    {
        image::Image img(8, plot_size, plot_size, 3);

        // All black bg
        img.fill(0);

        // Draw the "target-like" plot with elevation rings
        float radius = 0.45;
        float radius1 = plot_size * radius * (3.0 / 9.0);
        float radius2 = plot_size * radius * (6.0 / 9.0);
        float radius3 = plot_size * radius * (9.0 / 9.0);

        std::vector<double> color_green = {0, 1, 0};
        std::vector<double> color_red = {1, 0, 0};
        std::vector<double> color_orange = {1, 165.0 / 255.0, 0};
        std::vector<double> color_cyan = {0, 237.0 / 255.0, 1};

        img.draw_circle(plot_size / 2, plot_size / 2, radius1, color_green, false);
        img.draw_circle(plot_size / 2, plot_size / 2, radius2, color_green, false);
        img.draw_circle(plot_size / 2, plot_size / 2, radius3, color_green, false);

        img.draw_line(plot_size / 2, 0, plot_size / 2, plot_size - 1, color_green);
        img.draw_line(0, plot_size / 2, plot_size - 1, plot_size / 2, color_green);

        // Draw the satellite's trace
        if (upcoming_pass_points.size() > 1)
        {
            upcoming_passes_mtx.lock();
            for (int i = 0; i < (int)upcoming_pass_points.size() - 1; i++)
            {
                auto &p1 = upcoming_pass_points[i];
                auto &p2 = upcoming_pass_points[i + 1];

                float point_x1, point_x2, point_y1, point_y2;
                point_x1 = point_x2 = plot_size / 2;
                point_y1 = point_y2 = plot_size / 2;

                point_x1 += az_el_to_plot_x(plot_size, radius, p1.az, p1.el);
                point_y1 -= az_el_to_plot_y(plot_size, radius, p1.az, p1.el);

                point_x2 += az_el_to_plot_x(plot_size, radius, p2.az, p2.el);
                point_y2 -= az_el_to_plot_y(plot_size, radius, p2.az, p2.el);

                img.draw_line(point_x1, point_y1, point_x2, point_y2, color_orange);
            }
            upcoming_passes_mtx.unlock();
        }

        // Draw the current satellite position
        if (sat_current_pos.el > 0)
        {
            float point_x = plot_size / 2;
            float point_y = plot_size / 2;

            point_x += az_el_to_plot_x(plot_size, radius, sat_current_pos.az, sat_current_pos.el);
            point_y -= az_el_to_plot_y(plot_size, radius, sat_current_pos.az, sat_current_pos.el);

            img.draw_circle(point_x, point_y, 5, color_red, true);
        }

        if (rotator_handler && rotator_handler->is_connected())
        {
            {
                float point_x = plot_size / 2;
                float point_y = plot_size / 2;

                point_x += az_el_to_plot_x(plot_size, radius, rot_current_pos.az, rot_current_pos.el);
                point_y -= az_el_to_plot_y(plot_size, radius, rot_current_pos.az, rot_current_pos.el);

                img.draw_circle(point_x, point_y, 9, color_cyan, false);
            }

            if (rotator_engaged)
            {
                float point_x = plot_size / 2;
                float point_y = plot_size / 2;

                point_x += az_el_to_plot_x(plot_size, radius, rot_current_req_pos.az, rot_current_req_pos.el);
                point_y -= az_el_to_plot_y(plot_size, radius, rot_current_req_pos.az, rot_current_req_pos.el);

                img.draw_line(point_x - 5, point_y, point_x - 12, point_y, color_cyan);
                img.draw_line(point_x + 5, point_y, point_x + 12, point_y, color_cyan);
                img.draw_line(point_x, point_y - 5, point_x, point_y - 12, color_cyan);
                img.draw_line(point_x, point_y + 5, point_x, point_y + 12, color_cyan);
            }
        }

        return img;
    }
} // namespace satdump
