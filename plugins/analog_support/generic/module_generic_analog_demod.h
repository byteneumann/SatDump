#pragma once

#include "common/dsp/demod/quadrature_demod.h"
#include "pipeline/modules/demod/module_demod_base.h"

namespace generic_analog
{
    class GenericAnalogDemodModule : public satdump::pipeline::demod::BaseDemodModule
    {
        enum ModulationType : int
        {
            AM,
            NFM,
            USB,
            LSB,
            CW
        };

    protected:
        std::shared_ptr<dsp::RationalResamplerBlock<complex_t>> res;
        std::shared_ptr<dsp::QuadratureDemodBlock> qua;

        bool settings_changed = false;
        int upcoming_symbolrate = 0;
        bool record_demod_audio = false;
        ModulationType modulation_type = ModulationType::AM;

        bool play_audio;
        uint64_t audio_samplerate = 48e3;
        std::string udp_audio_host = "";
        int udp_audio_port = 0;
        float audio_gain = 1.0f;
        float cw_bfo_hz = 1000.0f;

        std::mutex proc_mtx;

    public:
        GenericAnalogDemodModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters);
        ~GenericAnalogDemodModule();
        void init();
        void stop();
        void process();
        void drawUI(bool window);

        bool enable_audio = false;

    private:
        std::string make_safe_string(const std::string &str);

    public:
        static std::string getID();
        virtual std::string getIDM() { return getID(); };
        static nlohmann::json getParams() { return {}; } // TODOREWORK
        static std::shared_ptr<ProcessingModule> getInstance(std::string input_file, std::string output_file_hint, nlohmann::json parameters);
    };
} // namespace generic_analog
