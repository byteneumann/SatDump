#include "autotrack.h"
#include "common/utils.h"
#include "init.h"
#include "logger.h"
#include "utils/thread_priority.h"
#include "utils/time.h"
#include <cctype>
#include <cmath>
#include <ctime>
#include <filesystem>

namespace
{
    std::string make_safe_token(const std::string &str)
    {
        std::string safe;
        for (unsigned char c : str)
        {
            if (std::isalnum(c))
                safe.push_back(static_cast<char>(c));
            else if (safe.empty() || safe.back() != '_')
                safe.push_back('_');
        }
        if (!safe.empty() && safe.back() == '_')
            safe.pop_back();
        return safe;
    }
} // namespace

std::string AutoTrackApp::prepare_pass_output_dir(time_t t, double freq, const std::string &pipeline_id, const nlohmann::json &params, int norad)
{
    std::tm *tm_utc = gmtime(&t);
    char ts_buf[32];
    if (tm_utc)
        std::strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%d_%H-%M", tm_utc);
    else
        std::snprintf(ts_buf, sizeof(ts_buf), "%lld", static_cast<long long>(t));

    std::string primary_tok = make_safe_token(pipeline_id);
    if (params.contains("modulation_type") && params["modulation_type"].is_string())
    {
        std::string mode = make_safe_token(params["modulation_type"].get<std::string>());
        if (!mode.empty())
            primary_tok = mode;
    }
    std::string folder_name = std::string(ts_buf) + "_" + primary_tok;

    int eff_norad = norad;
    if (params.contains("satellite_norad") && params["satellite_norad"].is_number())
        eff_norad = params["satellite_norad"].get<int>();
    if (eff_norad > 0)
        folder_name += "_" + std::to_string(eff_norad);

    std::string sat_name;
    if (params.contains("satellite_name") && params["satellite_name"].is_string())
        sat_name = make_safe_token(params["satellite_name"].get<std::string>());
    if (sat_name.empty() && eff_norad > 0 && satdump::db_keplers)
    {
        auto tle = satdump::db_keplers->get_from_norad(eff_norad);
        if (tle.has_value())
            sat_name = make_safe_token(tle->name);
    }
    if (!sat_name.empty())
        folder_name += "_" + sat_name;

    double eff_freq = freq;
    if (params.contains("satellite_frequency") && params["satellite_frequency"].is_number())
        eff_freq = params["satellite_frequency"].get<double>();
    long long hz = std::llround(eff_freq);
    if (hz > 0)
        folder_name += "_" + std::to_string(hz) + "Hz";

    std::string output_dir = d_output_folder + "/" + folder_name;
    std::filesystem::create_directories(output_dir);
    logger->info("Generated folder name : " + output_dir);
    return output_dir;
}

void AutoTrackApp::start_processing()
{
    if (is_processing)
        return;

    live_pipeline_mtx.lock();
    logger->trace("Start pipeline...");
    time_t pass_t = time(0);
    pipeline_params["samplerate"] = get_samplerate();
    pipeline_params["baseband_format"] = "cf32";
    pipeline_params["buffer_size"] = dsp::STREAM_BUFFER_SIZE; // This is required, as we WILL go over the (usually) default 8192 size
    pipeline_params["start_timestamp"] = (double)pass_t;     // Some pipelines need this

    try
    {
        pipeline_output_dir = prepare_pass_output_dir(pass_t, source_ptr->d_frequency, selected_pipeline.id, pipeline_params, active_norad);
        live_pipeline = std::make_unique<satdump::pipeline::LivePipeline>(selected_pipeline, pipeline_params, pipeline_output_dir);
        splitter->reset_output("live");
        live_pipeline->start(splitter->get_output("live"), main_thread_pool);
        splitter->set_enabled("live", true);

        is_processing = true;
    }
    catch (std::runtime_error &e)
    {
        logger->error(e.what());
    }

    live_pipeline_mtx.unlock();
}

void AutoTrackApp::stop_processing()
{
    if (is_processing)
    {
        live_pipeline_mtx.lock();
        logger->trace("Stop pipeline...");
        is_processing = false;
        splitter->set_enabled("live", false);
        live_pipeline->stop();

        if (d_settings.contains("finish_processing") && d_settings["finish_processing"].get<bool>() && live_pipeline->getOutputFile().size() > 0)
        {
            std::string input_file = live_pipeline->getOutputFile();
            satdump::pipeline::Pipeline selected_pipeline_ = selected_pipeline;
            std::string pipeline_output_dir_ = pipeline_output_dir;
            nlohmann::json pipeline_params_ = pipeline_params;
            auto fun = [selected_pipeline_, pipeline_output_dir_, input_file, pipeline_params_](int)
            {
                satdump::setLowestThreadPriority(); // TODOREWORK namespace remove
                satdump::pipeline::Pipeline pipeline = selected_pipeline_;
                int start_level = pipeline.live_cfg.normal_live[pipeline.live_cfg.normal_live.size() - 1];
                std::string input_level = pipeline.steps[start_level].level;
                pipeline.run(input_file, pipeline_output_dir_, pipeline_params_, input_level);
                logger->info("Pipeline Processing Done!");
            };
            main_thread_pool.push(fun);
        }

        live_pipeline.reset();
        live_pipeline_mtx.unlock();
    }
}

void AutoTrackApp::start_recording()
{
    splitter->set_enabled("record", true);

    std::string filename = d_output_folder + "/" + prepareBasebandFileName(satdump::getTime(), get_samplerate(), frequency_hz);
    std::string recorder_filename = file_sink->start_recording(filename, get_samplerate());
    logger->info("Recording to " + recorder_filename);
    is_recording = true;
}

void AutoTrackApp::stop_recording()
{
    if (is_recording)
    {
        file_sink->stop_recording();
        splitter->set_enabled("record", false);
        //  recorder_filename = "";
        is_recording = false;
    }
}