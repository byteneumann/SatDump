#include "module_generic_analog_demod.h"
#include "common/audio/audio_sink.h"
#include "common/dsp/io/wav_writer.h"
#include "core/config.h"
#include "imgui/imgui.h"
#include "logger.h"
#include <cmath>
#include <ctime>
#include <filesystem>
#include <volk/volk.h>
#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace generic_analog
{
    GenericAnalogDemodModule::GenericAnalogDemodModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters) : BaseDemodModule(input_file, output_file_hint, parameters)
    {
        name = "Generic Analog Demodulator (WIP)";
        show_freq = false;
        play_audio = satdump::satdump_cfg.shouldPlayAudio();

        constellation.d_hscale = 1.0; // 80.0 / 100.0;
        constellation.d_vscale = 0.5; // 20.0 / 100.0;

        MIN_SPS = 1;
        MAX_SPS = 1e9;

        upcoming_symbolrate = d_symbolrate;
        if (d_parameters.contains("bandwidth"))
        {
            upcoming_symbolrate = d_parameters["bandwidth"];
            settings_changed = true;
        }

        if (d_parameters.contains("record_demod_audio"))
        {
            record_demod_audio = d_parameters["record_demod_audio"];
        }

        if (d_parameters.contains("udp_audio_port"))
        {
            udp_audio_port = d_parameters["udp_audio_port"];
        }
        if (d_parameters.contains("udp_audio_host"))
        {
            udp_audio_host = d_parameters["udp_audio_host"];
        }
        if (udp_audio_port > 0 && udp_audio_host.empty())
        {
            udp_audio_host = "127.0.0.1";
        }
        if (d_parameters.contains("audio_gain"))
        {
            audio_gain = d_parameters["audio_gain"].get<float>();
            if (audio_gain < 0.0f)
                audio_gain = 0.0f;
        }
        if (d_parameters.contains("cw_bfo_hz"))
        {
            cw_bfo_hz = d_parameters["cw_bfo_hz"].get<float>();
            if (cw_bfo_hz < 100.0f)
                cw_bfo_hz = 100.0f;
            if (cw_bfo_hz > 12000.0f)
                cw_bfo_hz = 12000.0f;
        }

        // modulation_type
        if (d_parameters.contains("modulation_type"))
        {
            const std::string &mod = d_parameters["modulation_type"];
            if (mod == "NFM")
            {
                modulation_type = ModulationType::NFM;
            }
            else if (mod == "AM")
            {
                modulation_type = ModulationType::AM;
            }
            else if (mod == "USB")
            {
                modulation_type = ModulationType::USB;
            }
            else if (mod == "LSB")
            {
                modulation_type = ModulationType::LSB;
            }
            else if (mod == "CW")
            {
                modulation_type = ModulationType::CW;
            }
        }
    }

    void GenericAnalogDemodModule::init()
    {
        BaseDemodModule::initb();

        // Resampler to BW
        //    res = std::make_shared<dsp::RationalResamplerBlock<complex_t>>(agc->output_stream, d_symbolrate, final_samplerate);

        // Quadrature demod
        //  qua = std::make_shared<dsp::QuadratureDemodBlock>(res->output_stream, dsp::hz_to_rad(d_symbolrate / 2, d_symbolrate));
    }

    GenericAnalogDemodModule::~GenericAnalogDemodModule() {}

    void GenericAnalogDemodModule::process()
    {
        if (input_data_type == satdump::pipeline::DATA_FILE)
            filesize = file_source->getFilesize();
        else
            filesize = 0;

        const bool output_to_file = output_data_type == satdump::pipeline::DATA_FILE || record_demod_audio;

        std::string output_file_hint = d_output_file_hint;
        if (output_to_file)
        {
            time_t ts_val = time(0);
            if (d_parameters.contains("start_timestamp") && d_parameters["start_timestamp"].is_number())
            {
                double start_ts = d_parameters["start_timestamp"].get<double>();
                if (start_ts > 0)
                    ts_val = static_cast<time_t>(start_ts);
            }
            std::tm *tm_utc = gmtime(&ts_val);
            char ts_buf[32];
            if (tm_utc)
                std::strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%d_%H-%M", tm_utc);
            else
                std::snprintf(ts_buf, sizeof(ts_buf), "%lld", static_cast<long long>(ts_val));

            const char *mode_str = "AM";
            if (modulation_type == ModulationType::NFM)
                mode_str = "NFM";
            else if (modulation_type == ModulationType::USB)
                mode_str = "USB";
            else if (modulation_type == ModulationType::LSB)
                mode_str = "LSB";
            else if (modulation_type == ModulationType::CW)
                mode_str = "CW";

            std::string stem = std::string(ts_buf) + "_" + mode_str;

            // append satellite NORAD number
            if (d_parameters.contains("satellite_norad") && d_parameters["satellite_norad"].is_number())
            {
                long long norad = std::llround(d_parameters["satellite_norad"].get<double>());
                if (norad > 0)
                    stem += "_" + std::to_string(norad);
            }

            // append satellite name
            if (d_parameters.contains("satellite_name") && d_parameters["satellite_name"].is_string())
            {
                std::string sname = make_safe_string(d_parameters["satellite_name"].get<std::string>());
                if (!sname.empty())
                    stem += "_" + sname;
            }

            // append satellite downlink frequency
            if (d_parameters.contains("satellite_frequency") && d_parameters["satellite_frequency"].is_number())
            {
                long long hz = std::llround(d_parameters["satellite_frequency"].get<double>());
                if (hz > 0)
                    stem += "_" + std::to_string(hz) + "Hz";
            }

            std::filesystem::path base_hint(d_output_file_hint);
            std::filesystem::path parent_dir = base_hint.parent_path();
            output_file_hint = (parent_dir.empty() ? std::filesystem::path(stem) : (parent_dir / stem)).string();

            data_out = std::ofstream(output_file_hint + ".wav", std::ios::binary);
            d_output_file = output_file_hint + ".wav";
        }

        logger->info("Using input baseband " + d_input_file);
        logger->info("Demodulating to " + output_file_hint + ".wav");
        logger->info("Buffer size : " + std::to_string(d_buffer_size));

        time_t lastTime = 0;

        // Start
        BaseDemodModule::start();
        //    res->start();
        //    qua->start();

        // Buffers to wav
        int16_t *output_wav_buffer = new int16_t[d_buffer_size * 100];
        int16_t *output_wav_buffer_resamp = new int16_t[d_buffer_size * 200];
        uint64_t final_data_size = 0;
        dsp::WavWriter wave_writer(data_out);
        if (output_to_file)
            wave_writer.write_header(audio_samplerate, 1);

        int udp_sock = -1;
#ifndef _WIN32
        struct sockaddr_in udp_addr{};
        if (udp_audio_port > 0 && !udp_audio_host.empty())
        {
            udp_addr.sin_family = AF_INET;
            udp_addr.sin_port = htons(static_cast<uint16_t>(udp_audio_port));
            if (inet_pton(AF_INET, udp_audio_host.c_str(), &udp_addr.sin_addr) == 1)
            {
                udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
                if (udp_sock >= 0)
                    logger->info("Streaming live PCM audio over UDP to " + udp_audio_host + ":" + std::to_string(udp_audio_port) +
                                 (audio_gain != 1.0f ? (" (audio_gain=" + std::to_string(audio_gain) + ")") : ""));
                else
                    logger->warn("Failed to open UDP socket for audio streaming");
            }
            else
            {
                logger->warn("Invalid udp_audio_host IPv4 address: " + udp_audio_host);
            }
        }
#endif

        std::shared_ptr<audio::AudioSink> audio_sink;
        if (input_data_type != satdump::pipeline::DATA_FILE && audio::has_sink())
        {
            enable_audio = true;
            audio_sink = audio::get_default_sink();
            audio_sink->set_samplerate(audio_samplerate);
            audio_sink->start();
        }

        /////////////
        dsp::RationalResamplerBlock<complex_t> input_resamp(nullptr, d_symbolrate, final_samplerate);
        dsp::RationalResamplerBlock<complex_t> audio_resamp_c(nullptr, audio_samplerate, d_symbolrate);
        dsp::QuadratureDemodBlock quad_demod(nullptr, dsp::hz_to_rad(d_symbolrate / 2, d_symbolrate));
        complex_t *work_buffer_complex = dsp::create_volk_buffer<complex_t>(d_buffer_size);
        float *work_buffer_float = dsp::create_volk_buffer<float>(d_buffer_size);
        complex_t *ssb_shift_buf = dsp::create_volk_buffer<complex_t>(d_buffer_size * 2);
        complex_t *ssb_audio_buf = dsp::create_volk_buffer<complex_t>(d_buffer_size * 200);
        double ssb_pre_phase = 0.0;
        double ssb_post_phase = 0.0;

        int dat_size = 0;
        while (demod_should_run())
        {
            dat_size = agc->output_stream->read();

            if (dat_size <= 0)
            {
                agc->output_stream->flush();
                continue;
            }

#if 1
            proc_mtx.lock();

            if (settings_changed)
            {
                if (upcoming_symbolrate > 0)
                {
                    d_symbolrate = upcoming_symbolrate;
                    input_resamp.set_ratio(d_symbolrate, final_samplerate);
                    audio_resamp_c.set_ratio(audio_samplerate, d_symbolrate);
                    quad_demod.set_gain(dsp::hz_to_rad(d_symbolrate / 2, d_symbolrate));
                }

                settings_changed = false;
            }

            int final_out = 0;
            if (modulation_type == ModulationType::USB || modulation_type == ModulationType::LSB || modulation_type == ModulationType::CW)
            {
                double pre_shift_hz = 0.0;
                if (modulation_type == ModulationType::USB)
                    pre_shift_hz = -0.5 * (double)d_symbolrate;
                else if (modulation_type == ModulationType::LSB)
                    pre_shift_hz = 0.5 * (double)d_symbolrate;

                complex_t *resamp_in = agc->output_stream->readBuf;
                if (pre_shift_hz != 0.0)
                {
                    double dphi = (2.0 * M_PI * pre_shift_hz) / (double)final_samplerate;
                    for (int i = 0; i < dat_size; i++)
                    {
                        float c = std::cos(ssb_pre_phase);
                        float s = std::sin(ssb_pre_phase);
                        complex_t x = resamp_in[i];
                        ssb_shift_buf[i] = complex_t(x.real * c - x.imag * s, x.real * s + x.imag * c);
                        ssb_pre_phase += dphi;
                    }
                    ssb_pre_phase = std::fmod(ssb_pre_phase, 2.0 * M_PI);
                    resamp_in = ssb_shift_buf;
                }

                int nout = input_resamp.process(resamp_in, dat_size, work_buffer_complex);
                final_out = audio_resamp_c.process(work_buffer_complex, nout, ssb_audio_buf);

                double post_shift_hz = (double)cw_bfo_hz;
                if (modulation_type == ModulationType::USB)
                    post_shift_hz = 0.5 * (double)d_symbolrate;
                else if (modulation_type == ModulationType::LSB)
                    post_shift_hz = -0.5 * (double)d_symbolrate;

                double dphi_post = (2.0 * M_PI * post_shift_hz) / (double)audio_samplerate;
                for (int i = 0; i < final_out; i++)
                {
                    float c = std::cos(ssb_post_phase);
                    float s = std::sin(ssb_post_phase);
                    complex_t z = ssb_audio_buf[i];
                    float re = (z.real * c - z.imag * s) * audio_gain;
                    if (re > 1.0f)
                        re = 1.0f;
                    if (re < -1.0f)
                        re = -1.0f;
                    output_wav_buffer_resamp[i] = static_cast<int16_t>(std::lround(re * 32767.0f));
                    ssb_post_phase += dphi_post;
                }
                ssb_post_phase = std::fmod(ssb_post_phase, 2.0 * M_PI);
            }
            else
            {
                int nout = input_resamp.process(agc->output_stream->readBuf, dat_size, work_buffer_complex);

                if (modulation_type == ModulationType::NFM)
                    nout = quad_demod.process(work_buffer_complex, nout, work_buffer_float);
                else if (modulation_type == ModulationType::AM)
                    volk_32fc_magnitude_32f((float *)work_buffer_float, (lv_32fc_t *)work_buffer_complex, nout);

                // Into const
                constellation.pushFloatAndGaussian(work_buffer_float, nout);

                for (int i = 0; i < nout; i++)
                {
                    float s = work_buffer_float[i] * audio_gain;
                    if (s > 1.0f)
                        s = 1.0f;
                    if (s < -1.0f)
                        s = -1.0f;
                    work_buffer_float[i] = s;
                }

                volk_32f_s32f_convert_16i(output_wav_buffer, (float *)work_buffer_float, 32767, nout);

                final_out = audio::AudioSink::resample_s16(output_wav_buffer, output_wav_buffer_resamp, d_symbolrate, audio_samplerate, nout, 1);
            }
            if (enable_audio && play_audio)
                audio_sink->push_samples(output_wav_buffer_resamp, final_out);
#ifndef _WIN32
            if (udp_sock >= 0 && final_out > 0)
            {
                const char *ptr = reinterpret_cast<const char *>(output_wav_buffer_resamp);
                size_t rem = static_cast<size_t>(final_out) * sizeof(int16_t);
                while (rem > 0)
                {
                    size_t n = rem > 1400 ? 1400 : rem;
                    sendto(udp_sock, ptr, n, 0, reinterpret_cast<const struct sockaddr *>(&udp_addr), sizeof(udp_addr));
                    ptr += n;
                    rem -= n;
                }
            }
#endif
            if (output_to_file)
            {
                data_out.write((char *)output_wav_buffer_resamp, final_out * sizeof(int16_t));
                final_data_size += final_out * sizeof(int16_t);
            }
            else if (udp_sock < 0)
            {
                output_fifo->write((uint8_t *)output_wav_buffer_resamp, final_out * sizeof(int16_t));
            }

            proc_mtx.unlock();
#else
            // Into const
            constellation.pushFloatAndGaussian(qua->output_stream->readBuf, qua->output_stream->getDataSize());

            for (int i = 0; i < dat_size; i++)
            {
                if (qua->output_stream->readBuf[i] > 1.0f)
                    qua->output_stream->readBuf[i] = 1.0f;
                if (qua->output_stream->readBuf[i] < -1.0f)
                    qua->output_stream->readBuf[i] = -1.0f;
            }

            volk_32f_s32f_convert_16i(output_wav_buffer, (float *)qua->output_stream->readBuf, 32767, dat_size);

            int final_out = audio::AudioSink::resample_s16(output_wav_buffer, output_wav_buffer_resamp, d_symbolrate, audio_samplerate, dat_size, 1);
            if (enable_audio && play_audio)
                audio_sink->push_samples(output_wav_buffer_resamp, final_out);
            if (output_data_type == DATA_FILE || record_live_audio)
            {
                data_out.write((char *)output_wav_buffer_resamp, final_out * sizeof(int16_t));
                final_data_size += final_out * sizeof(int16_t);
            }
            else
            {
                output_fifo->write((uint8_t *)output_wav_buffer_resamp, final_out * sizeof(int16_t));
            }
#endif

            agc->output_stream->flush();

            if (input_data_type == satdump::pipeline::DATA_FILE)
                progress = file_source->getPosition();

            if (time(NULL) % 10 == 0 && lastTime != time(NULL))
            {
                lastTime = time(NULL);
                if (input_data_type == satdump::pipeline::DATA_FILE && filesize > 0)
                    logger->info("Progress " + std::to_string(round(((double)progress / (double)filesize) * 1000.0) / 10.0) + "%%");
                else if (output_to_file)
                    logger->info("Recording live audio: " + std::to_string(final_data_size / 1024) + " KiB (" +
                                 std::to_string(final_data_size / (audio_samplerate * sizeof(int16_t))) + " s)");
            }
        }

        if (enable_audio)
            audio_sink->stop();
#ifndef _WIN32
        if (udp_sock >= 0)
            close(udp_sock);
#endif

        // Finish up WAV
        if (output_to_file)
        {
            wave_writer.finish_header(final_data_size);
            data_out.close();
        }

        delete[] output_wav_buffer;
        delete[] output_wav_buffer_resamp;
        volk_free(ssb_shift_buf);
        volk_free(ssb_audio_buf);

        logger->info("Demodulation finished");

        if (input_data_type == satdump::pipeline::DATA_FILE)
            stop();
    }

    void GenericAnalogDemodModule::stop()
    {
        // Stop
        BaseDemodModule::stop();
        // res->stop();
        //   qua->stop();
        agc->output_stream->stopReader();
    }

    void GenericAnalogDemodModule::drawUI(bool window)
    {
        ImGui::Begin(name.c_str(), NULL, window ? 0 : NOWINDOW_FLAGS);

        ImGui::BeginGroup();
        constellation.draw(); // Constellation
        ImGui::EndGroup();

        ImGui::SameLine();

        ImGui::BeginGroup();
        {
            ImGui::Button("Settings", {200 * ui_scale, 20 * ui_scale});

            proc_mtx.lock();
            ImGui::SetNextItemWidth(200 * ui_scale);
            ImGui::InputInt("Bandwidth##bandwidthsetting", &upcoming_symbolrate);
            ImGui::Checkbox("Record Audio##analogoption", &record_demod_audio);

            ImGui::RadioButton("NFM##analogoption", reinterpret_cast<int *>(&modulation_type), ModulationType::NFM);
            ImGui::SameLine();
            ImGui::RadioButton("AM##analogoption", reinterpret_cast<int *>(&modulation_type), ModulationType::AM);
            ImGui::SameLine();
            ImGui::RadioButton("USB##analogoption", reinterpret_cast<int *>(&modulation_type), ModulationType::USB);
            ImGui::RadioButton("LSB##analogoption", reinterpret_cast<int *>(&modulation_type), ModulationType::LSB);
            ImGui::SameLine();
            ImGui::RadioButton("CW##analogoption", reinterpret_cast<int *>(&modulation_type), ModulationType::CW);
            ImGui::SameLine();
            style::beginDisabled();
            ImGui::RadioButton("WFM##analogoption", false);
            style::endDisabled();

            if (ImGui::Button("Set###analogset"))
                settings_changed = true;
            proc_mtx.unlock();

            ImGui::Button("Signal", {200 * ui_scale, 20 * ui_scale});
            /* if (show_freq)
            {
                ImGui::Text("Freq : ");
                ImGui::SameLine();
                ImGui::TextColored(style::theme.orange, "%.0f Hz", display_freq);
            }
            snr_plot.draw(snr, peak_snr); */
            if (!d_is_streaming_input)
                if (ImGui::Checkbox("Show FFT", &show_fft))
                    fft_splitter->set_enabled("fft", show_fft);
            if (enable_audio)
            {
                const char *btn_icon, *label;
                ImVec4 color;
                if (play_audio)
                {
                    color = style::theme.green.Value;
                    btn_icon = u8"\uF028##aptaudio";
                    label = "Audio Playing";
                }
                else
                {
                    color = style::theme.red.Value;
                    btn_icon = u8"\uF026##aptaudio";
                    label = "Audio Muted";
                }

                ImGui::PushStyleColor(ImGuiCol_Text, color);
                if (ImGui::Button(btn_icon))
                    play_audio = !play_audio;
                ImGui::PopStyleColor();
                ImGui::SameLine();
                ImGui::TextUnformatted(label);
            }
        }
        ImGui::EndGroup();

        if (!d_is_streaming_input)
            ImGui::ProgressBar((double)progress / (double)filesize, ImVec2(ImGui::GetContentRegionAvail().x, 20 * ui_scale));

        drawStopButton();
        ImGui::End();
        drawFFT();
    }

    std::string GenericAnalogDemodModule::make_safe_string(const std::string &str)
    {
        std::string safe_str;
        for (const char c : str)
        {
            if (std::isalnum(c)) // character is alphanumeric
            {
                safe_str.push_back(c);
            }
            else if (safe_str.empty() || safe_str.back() != '_') // replace other characters with underscore
            {
                safe_str.push_back('_'); // but only once in a row
            }
        }
        if (!safe_str.empty() && safe_str.back() == '_') // remove trailing underscore
        {
            safe_str.pop_back();
        }
        return safe_str;
    }

    std::string GenericAnalogDemodModule::getID() { return "generic_analog_demod"; }

    std::shared_ptr<satdump::pipeline::ProcessingModule> GenericAnalogDemodModule::getInstance(std::string input_file, std::string output_file_hint, nlohmann::json parameters)
    {
        return std::make_shared<GenericAnalogDemodModule>(input_file, output_file_hint, parameters);
    }
} // namespace generic_analog
