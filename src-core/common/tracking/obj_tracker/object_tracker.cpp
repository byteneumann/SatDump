#include "object_tracker.h"
#include "common/geodetic/geodetic_coordinates.h"
#include "common/tracking/tle.h"
#include "common/utils.h"
#include "core/plugin.h"
#include "init.h"

namespace satdump
{
    ObjectTracker::ObjectTracker(bool is_gui) : is_gui(is_gui)
    {
        auto &tle_registry = db_keplers->all_;
        if (tle_registry.size() > 0)
        {
            has_tle = true;
            current_satellite_norad = tle_registry[0].norad;
            current_satellite_name = tle_registry[0].name;
        }

        for (auto &tle : tle_registry)
            satoptions.push_back(tle.name);

        satellite_observer_station = predict_create_observer("Main", 0, 0, 0);

        // Updates on registry updates
        eventBus->register_handler<TLEsUpdatedEvent>(
            [this](TLEsUpdatedEvent)
            {
                general_mutex.lock();

                auto &tle_registry = db_keplers->all_;
                if (tle_registry.size() > 0)
                    has_tle = true;

                satoptions.clear();
                for (auto &tle : tle_registry)
                    satoptions.push_back(tle.name);

                if (current_satellite_norad > 0)
                {
                    bool found = false;
                    for (int i = 0; i < (int)tle_registry.size(); i++)
                    {
                        if (tle_registry[i].norad == current_satellite_norad)
                        {
                            current_satellite_id = i;
                            current_satellite_name = tle_registry[i].name;
                            found = true;
                            break;
                        }
                    }
                    if (!found)
                    {
                        if (current_satellite_id < 0 || current_satellite_id >= (int)tle_registry.size())
                            current_satellite_id = 0;
                        if (current_satellite_name.empty())
                        {
                            auto tle = db_keplers->get_from_norad(current_satellite_norad);
                            if (tle.has_value())
                                current_satellite_name = tle->name;
                        }
                    }
                    if (tracking_mode == TRACKING_SATELLITE)
                        backend_needs_update = true;
                }
                else if (current_satellite_id < 0 || current_satellite_id >= (int)tle_registry.size())
                {
                    current_satellite_id = 0;
                }

                general_mutex.unlock();
            });

        // Start threads
        backend_thread = std::thread(&ObjectTracker::backend_run, this);
        rotatorth_thread = std::thread(&ObjectTracker::rotatorth_run, this);
    }

    ObjectTracker::~ObjectTracker()
    {
        backend_should_run = false;
        if (backend_thread.joinable())
            backend_thread.join();

        rotatorth_should_run = false;
        if (rotatorth_thread.joinable())
            rotatorth_thread.join();

        predict_destroy_observer(satellite_observer_station);

        if (satellite_object != nullptr)
            predict_destroy_orbital_elements(satellite_object);
    }

    void ObjectTracker::setQTH(double qth_lon, double qth_lat, double qth_alt)
    {
        general_mutex.lock();
        this->qth_lon = qth_lon;
        this->qth_lat = qth_lat;
        this->qth_alt = qth_alt;
        if (satellite_observer_station != nullptr)
            predict_destroy_observer(satellite_observer_station);
        satellite_observer_station = predict_create_observer("Main", qth_lat * DEG_TO_RAD, qth_lon * DEG_TO_RAD, qth_alt);
        backend_needs_update = true;
        general_mutex.unlock();
    }

    void ObjectTracker::setObject(TrackingMode mode, int objid, const std::string &display_name)
    {
        general_mutex.lock();
        tracking_mode = TRACKING_NONE;
        custom_satellite_name = (mode == TRACKING_SATELLITE) ? display_name : "";

        if (mode == TRACKING_HORIZONS)
        {
            if (horizonsoptions.size() == 1)
                horizonsoptions = pullHorizonsList();
            for (int i = 0; i < (int)horizonsoptions.size(); i++)
            {
                if (horizonsoptions[i].first == objid)
                {
                    tracking_mode = TRACKING_HORIZONS;
                    current_horizons_id = i;
                    break;
                }
            }
        }
        else if (mode == TRACKING_SATELLITE)
        {
            auto &tle_registry = db_keplers->all_;
            if (satoptions.size() != tle_registry.size())
            {
                satoptions.clear();
                for (auto &tle : tle_registry)
                    satoptions.push_back(tle.name);
            }
            bool found = false;
            for (int i = 0; i < (int)tle_registry.size(); i++)
            {
                if (tle_registry[i].norad == objid)
                {
                    tracking_mode = TRACKING_SATELLITE;
                    current_satellite_id = i;
                    current_satellite_norad = objid;
                    current_satellite_name = tle_registry[i].name;
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                auto tle = db_keplers->get_from_norad(objid);
                if (tle.has_value())
                {
                    tracking_mode = TRACKING_SATELLITE;
                    current_satellite_id = -1;
                    current_satellite_norad = objid;
                    current_satellite_name = tle->name;
                }
            }
        }

        backend_needs_update = true;
        general_mutex.unlock();
    }

    void ObjectTracker::setMinElevation(float min_el)
    {
        general_mutex.lock();
        if (min_el < 0)
            min_el = 0;
        if (min_el > 90)
            min_el = 90;
        if (min_elevation != min_el)
        {
            min_elevation = min_el;
            backend_needs_update = true;
        }
        general_mutex.unlock();
    }

    void ObjectTracker::setRotator(std::shared_ptr<rotator::RotatorHandler> rot)
    {
        rotator_handler_mtx.lock();
        rotator_handler = rot;
        rotator_handler_mtx.unlock();
    }

    void ObjectTracker::setRotatorEngaged(bool v)
    {
        rotator_handler_mtx.lock();
        rotator_engaged = v;
        rotator_handler_mtx.unlock();
    }

    void ObjectTracker::setRotatorTracking(bool v)
    {
        rotator_handler_mtx.lock();
        rotator_tracking = v;
        rotator_handler_mtx.unlock();
    }

    void ObjectTracker::setRotatorReqPos(float az, float el)
    {
        rotator_handler_mtx.lock();
        rot_current_req_pos.az = az;
        rot_current_req_pos.el = el;
        rotator_handler_mtx.unlock();
    }
} // namespace satdump
