#include "autotrack.h"
#include "logger.h"

void AutoTrackApp::start_device()
{
    if (is_started)
        return;

    set_frequency(frequency_hz);

    try
    {
        current_samplerate = source_ptr->get_samplerate();
        if (current_samplerate == 0)
            throw satdump_exception("Samplerate not set!");

        source_ptr->start();

        // if (current_decimation > 1)
        // {
        //     decim_ptr = std::make_shared<dsp::SmartResamplerBlock<complex_t>>(source_ptr->output_stream, 1, current_decimation);
        //     decim_ptr->start();
        //     logger->info("Setting up resampler...");
        //}

        if (d_parameters.contains("fft_enable") && d_parameters["fft_enable"])
        {
            configure_fft_settings(get_samplerate());
        }

        splitter->input_stream = /*current_decimation > 1 ? decim_ptr->output_stream :*/ source_ptr->output_stream;
        splitter->start();
        is_started = true;
        if (fft)
        {
            splitter->set_enabled("fft", true);
            web_fft_is_enabled = true;
        }
    }
    catch (std::runtime_error &e)
    {
        logger->error(e.what());
    }
}

void AutoTrackApp::stop_device()
{
    if (!is_started)
        return;

    if (fft && web_fft_is_enabled)
    {
        splitter->set_enabled("fft", false);
        web_fft_is_enabled = false;
    }
    splitter->stop_tmp();
    // if (current_decimation > 1)
    //     decim_ptr->stop();
    source_ptr->stop();
    is_started = false;
}
