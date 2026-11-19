/* -*- c++ -*- */
/*
 * Author: Hui HUANG
 * Email: hui.huang@uni.lu
 * Date: 04/2025
 *
 * Copyright 2025 SnT.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * SCORA-FIX (bachelor-kopi, nov 2026):
 *   1. Omstart av bladeRF foer hvert sweep (lukk, aapne, sett opp kanaler og quick tune
 *      paa nytt), pluss en kasserings-puls. Hvert sweep starter dermed som sweep 0.
 *      Styres med SCORA_FIX_REOPEN: ikke satt -> PAA, SCORA_FIX_REOPEN=0 -> AV.
 *   2. TX-kompensasjon innenfor sweepet. Styres med SCORA_FIX_COMP (samples per puls):
 *      ikke satt -> 2, SCORA_FIX_COMP=0 -> av, annet tall -> det tallet.
 *   3. (19.11.2026) Robust omstart:
 *      - ryddig lukking (kanaler av, pause, close) og 500 ms pause foer aapning
 *      - strommene skrus paa ETTER frekvenslisten, rett foer kasserings-pulsen.
 *        Styres med SCORA_FIX_LATE_ENABLE: ikke satt -> PAA, SCORA_FIX_LATE_ENABLE=0 -> AV
 *        (gammel rekkefoelge).
 *      - ett nytt forsoek hvis omstarten feiler, foer sweepet hoppes over
 *      - ingen krasj hvis bladeRF ikke ble funnet ved oppstart
 *      - RX-strommen (bladerf_sync_config) settes opp foerst etter at begge RX-kanalene
 *        er paa. Ellers stopper/starter libbladeRF en levende RX-strom naar REF_RX skrus
 *        paa, og det var dette som laaste USB-brikken. Styres med SCORA_FIX_RX_SYNC_LAST:
 *        ikke satt -> PAA, SCORA_FIX_RX_SYNC_LAST=0 -> AV.
 * Endringer er merket med "SCORA-FIX".
 */

#include "sfcw_radar_cc_impl.h"
#include <gnuradio/io_signature.h>
#include <volk/volk.h>
#include <gnuradio/math.h>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <chrono>
#include "bladerf_device.h"

namespace gr {
namespace sfcwRadar {

/* SCORA-FIX: RX-strommen settes opp etter at RX-kanalene er paa som standard, SCORA_FIX_RX_SYNC_LAST=0 slaar det av */
static bool scora_fix_rx_sync_last(){
    const char *v = std::getenv("SCORA_FIX_RX_SYNC_LAST");
    if (v == nullptr || v[0] == '\0') {
        return true;
    }
    return std::strcmp(v, "0") != 0;
}

/* SCORA-FIX: strommene skrus paa etter frekvenslisten som standard, SCORA_FIX_LATE_ENABLE=0 slaar det av */
static bool scora_fix_late_enable(){
    const char *v = std::getenv("SCORA_FIX_LATE_ENABLE");
    if (v == nullptr || v[0] == '\0') {
        return true;
    }
    return std::strcmp(v, "0") != 0;
}

/* SCORA-FIX: kompensasjon i samples per puls, standard 2.0 */
static double scora_fix_comp(){
    const char *v = std::getenv("SCORA_FIX_COMP");
    if (v == nullptr || v[0] == '\0') {
        return 2.0;
    }
    return std::atof(v);
}

/* SCORA-FIX: gjenbruk av frekvenslista ved omstart er AV som standard, SCORA_FIX_REUSE_QT=1 slaar den paa */
static bool scora_fix_reuse_qt(){
    const char *v = std::getenv("SCORA_FIX_REUSE_QT");
    return v != nullptr && std::strcmp(v, "1") == 0;
}

/* SCORA-FIX: omstart per sweep er paa som standard, SCORA_FIX_REOPEN=0 slaar den av */
static bool scora_fix_reopen(){
    const char *v = std::getenv("SCORA_FIX_REOPEN");
    if (v == nullptr || v[0] == '\0') {
        return true;
    }
    return std::strcmp(v, "0") != 0;
}

using output_type = gr_complex;
sfcw_radar_cc::sptr sfcw_radar_cc::make(bladerf_frequency start_freq,
                                                  int num_steps,
                                                  bladerf_frequency step_size,
                                                  int samp_rate,
                                                  bladerf_gain rx_gain,
                                                  bladerf_gain tx_gain,
                                                  bladerf_gain ref_gain,
                                                  bool enable_biastee,
                                                  size_t burst_len,
                                                  size_t recv_buf_len,
                                                  size_t num_buffers,
                                                  size_t buffer_size,
                                                  size_t num_transfers,
                                                  float pulse_amplitude,
                                                  float cw_frequency,
                                                  bool isChirp,
                                                  float chirp_bandwidth,
                                                  float schedule_delay_ms)
{
    return gnuradio::make_block_sptr<sfcw_radar_cc_impl>(start_freq,
                                                              num_steps,
                                                              step_size,
                                                              samp_rate,
                                                              rx_gain,
                                                              tx_gain,
                                                              ref_gain,
                                                              enable_biastee,
                                                              burst_len,
                                                              recv_buf_len,
                                                              num_buffers,
                                                              buffer_size,
                                                              num_transfers,
                                                              pulse_amplitude,
                                                              cw_frequency,
                                                              isChirp,
                                                              chirp_bandwidth,
                                                              schedule_delay_ms);
}


/*
 * The private constructor
 */
sfcw_radar_cc_impl::sfcw_radar_cc_impl(bladerf_frequency start_freq,
                                                 int num_steps,
                                                 bladerf_frequency step_size,
                                                 int samp_rate,
                                                 bladerf_gain rx_gain,
                                                 bladerf_gain tx_gain,
                                                 bladerf_gain ref_gain,
                                                 bool enable_biastee,
                                                 size_t burst_len,
                                                 size_t recv_buf_len,
                                                 size_t num_buffers,
                                                 size_t buffer_size,
                                                 size_t num_transfers,
                                                 float pulse_amplitude,
                                                 float cw_frequency,
                                                 bool isChirp,
                                                 float chirp_bandwidth,
                                                 float schedule_delay_ms)
    : gr::sync_block("sfcw_radar_cc",
                     gr::io_signature::make(0, 0, 0),
                     gr::io_signature::make(
                         NUM_RX_CHANNELS /* min outputs */, NUM_RX_CHANNELS /*max outputs */, sizeof(output_type)))
{
    /**
     * register the message port
     * the module starts sweep the frequencies upon reception of a "scan" message
     * */
    message_port_register_in(pmt::mp("scan"));
    set_msg_handler(pmt::mp("scan"),[this](const pmt::pmt_t& msg){handle_scan_msg(msg);});
    
    /**
    * save input parameters
    * */
    d_samp_rate = samp_rate;
    d_burst_len = burst_len;
    d_num_steps = num_steps;
    d_recv_len = recv_buf_len;

    if(d_recv_len < d_burst_len){
        std::cout << "WARNING: recv_len is smaller than burst_len" << std::endl;
    }

    d_pulse_amplitude = pulse_amplitude;
    d_cw_frequency = cw_frequency;
    d_isChirp = isChirp;
    d_chirp_bandwidth = chirp_bandwidth;

    d_fix_comp = scora_fix_comp();     /* SCORA-FIX */
    d_fix_reopen = scora_fix_reopen(); /* SCORA-FIX */
    d_fix_reuse_qt = scora_fix_reuse_qt(); /* SCORA-FIX */
    d_fix_late_enable = scora_fix_late_enable(); /* SCORA-FIX */
    d_fix_rx_sync_last = scora_fix_rx_sync_last(); /* SCORA-FIX */
    std::cout << "##############################################################" << std::endl;
    std::cout << "# SCORA-FIX AKTIV: RX-strom settes opp etter RX-kanalene: "
              << (d_fix_rx_sync_last ? "PAA" : "AV (SCORA_FIX_RX_SYNC_LAST=0)") << std::endl;
    std::cout << "# SCORA-FIX AKTIV: strommer paa etter frekvenslisten: "
              << (d_fix_late_enable ? "PAA" : "AV (SCORA_FIX_LATE_ENABLE=0)") << std::endl;
    std::cout << "# SCORA-FIX AKTIV: omstart foer hvert sweep: "
              << (d_fix_reopen ? "PAA" : "AV (SCORA_FIX_REOPEN=0)") << std::endl;
    std::cout << "# SCORA-FIX AKTIV: gjenbruk frekvensliste ved omstart: "
              << (d_fix_reuse_qt ? "PAA (SCORA_FIX_REUSE_QT=1)" : "AV") << std::endl;
    std::cout << "# SCORA-FIX AKTIV: TX-kompensasjon " << d_fix_comp
              << " samples per puls" << (d_fix_comp == 0.0 ? " (AV)" : "") << std::endl;
    std::cout << "##############################################################" << std::endl;
    std::cout << "**************************Summary of Radar parameters*************************" << std::endl;
    std::cout << "Start frequency: " << start_freq << std::endl;
    std::cout << "Bandiwdth between two consecutive frequency step: " << step_size << std::endl;
    std::cout << "Num of steps: " << num_steps << std::endl;
    std::cout << "Max frequency: " << start_freq + step_size * (num_steps-1) << std::endl; 
    std::cout << "Sampling rate: " << samp_rate << std::endl; 
    std::cout << "burst_len: " << d_burst_len << std::endl;
    std::cout << "recv_len: " << d_recv_len << std::endl;
    std::cout << "Is biastee enabled: " << enable_biastee << std::endl; 
    std::cout << "Is chirp waveform used:" << d_isChirp << std::endl; 
    
    /**
     * FPGA time steps to wait for transmission after frequency tunning
     * */
    d_ts_inc = (uint64_t)(d_samp_rate * schedule_delay_ms)/1000;
    
    init_sample_buffers();

    /**
     * Set input/ouput contrains based on the d_recv_len
     * */
    //two rxs
    set_output_multiple(NUM_RX_CHANNELS);
    set_min_noutput_items(d_recv_len*num_steps);
    set_min_output_buffer(d_recv_len*num_steps*NUM_RX_CHANNELS);
    
    /**
     * Initialize device
     */ 
    std::cout << "*************************Initialize device************************" <<std::endl;
    d_scan = false;
    d_continuous_scan_flag = false;

    bladeRF = new BladerfDevice();
    bladeRF->set_tx_compensation(d_fix_comp); /* SCORA-FIX */
    bladeRF->set_defer_enable(d_fix_late_enable); /* SCORA-FIX */
    bladeRF->set_rx_sync_last(d_fix_rx_sync_last); /* SCORA-FIX */

    if(bladeRF->openDevice()){
        int status = 0;
        //device opened, configure tx and rx channels
        struct channel_config radar_tx_config;
        radar_tx_config.channel = RADAR_TX;
        radar_tx_config.frequency = start_freq;
        radar_tx_config.bandwidth = d_samp_rate/2;
        radar_tx_config.samplerate = d_samp_rate;
        radar_tx_config.gain = tx_gain;

        //channel_config does not have pointer so this create a copy 
        struct channel_config ref_tx_config = radar_tx_config;
        ref_tx_config.channel = REF_TX;
        ref_tx_config.gain = ref_gain;
        
        struct channel_config radar_rx_config = radar_tx_config;
        radar_rx_config.channel = RADAR_RX;
        radar_rx_config.gain = rx_gain;
        //radar_rx_config.gain_mode = BLADERF_GAIN_AUTOMATIC;

        struct channel_config ref_rx_config = radar_tx_config;
        ref_rx_config.channel = REF_RX;
        ref_rx_config.gain = ref_gain;
        //ref_rx_config.gain_mode = BLADERF_GAIN_AUTOMATIC;
        
        /**usb buffer configuration*/
        usb_buffer_config buf_config;
        buf_config.num_buffers = num_buffers;
        buf_config.buffer_size = buffer_size;
        buf_config.num_transfers = num_transfers;
        if(NUM_TX_CHANNELS==1){
            status = bladeRF->enable_channels(&radar_tx_config, &radar_rx_config, nullptr, &ref_rx_config, &buf_config, enable_biastee);
        }else{
            status = bladeRF->enable_channels(&radar_tx_config, &radar_rx_config, &ref_tx_config, &ref_rx_config, &buf_config, enable_biastee);
        }
        if(status!=0){
            std::cerr << "Failed to enable rx channels" << std::endl;
            bladeRF->closeDevice();
            return;
        }


        //tx and rx channels all enabled, set quick tune
        frequency_plan_config frequency_plan;
        frequency_plan.start_freq = start_freq;
        frequency_plan.num_steps = num_steps;
        frequency_plan.step_size = step_size;
        
        status = bladeRF->set_quick_tune(&frequency_plan);
        if(status!=0){
            std::cerr << "Set quick tune failed" << std::endl;
            bladeRF->closeDevice();
            return;
        }
        /* SCORA-FIX: skru paa strommene naa, etter frekvenslisten */
        if (d_fix_late_enable) {
            status = bladeRF->start_streams();
            if (status != 0) {
                std::cerr << "SCORA-FIX: klarte ikke skru paa strommene" << std::endl;
                bladeRF->closeDevice();
                return;
            }
        }
        /* SCORA-FIX: lagre oppsettet, slik at reopen_device() kan gjenta det */
        d_cfg_radar_tx = radar_tx_config;
        d_cfg_ref_tx = ref_tx_config;
        d_cfg_radar_rx = radar_rx_config;
        d_cfg_ref_rx = ref_rx_config;
        d_cfg_buf = buf_config;
        d_cfg_plan = frequency_plan;
        d_cfg_biastee = enable_biastee;
        d_cfg_valid = true;
        std::cout << "Device initialisation completed" << std::endl;
    }else{
        std::cerr << "Failed to open device" << std::endl;
    }
}

void sfcw_radar_cc_impl::init_sample_buffers(){
    /* Set up constraints */
    int const alignment_multiple = volk_get_alignment() / sizeof(gr_complex);
    set_alignment(std::max(1,alignment_multiple)); 
    
    /* Allocate memory for conversions in work() */
    size_t alignment = volk_get_alignment();
    /**
     * Bladerf accept int16_t as input and output samples in int16_t while gnuradio use 2x float to store one sample 
     * */
    _32fcbuf_in = reinterpret_cast<gr_complex *>(volk_malloc(NUM_TX_CHANNELS*d_burst_len*sizeof(gr_complex), alignment));
    _16icbuf_in = reinterpret_cast<int16_t *>(volk_malloc(2*NUM_TX_CHANNELS*d_burst_len*sizeof(int16_t), alignment));

    _32fcbuf_out = reinterpret_cast<gr_complex *>(volk_malloc(NUM_RX_CHANNELS*d_recv_len*sizeof(gr_complex), alignment));
    _16icbuf_out = reinterpret_cast<int16_t *>(volk_malloc(2*NUM_RX_CHANNELS*d_recv_len*sizeof(int16_t), alignment));
    
    _32fc_samples  = reinterpret_cast<gr_complex *>(volk_malloc(d_burst_len*sizeof(gr_complex), alignment));

    if(d_isChirp){
        generate_chirp_samples();
    }else{
        generate_pure_tone_samples();
    }
}

/*void sfcw_radar_cc_impl::generate_cw_samples(){
    memset(_32fcbuf_in,0,d_burst_len*NUM_TX_CHANNELS*sizeof(gr_complex));
    for (size_t i=0;i<d_burst_len*NUM_TX_CHANNELS;i++){
        _32fcbuf_in[i] += d_pulse_amplitude*exp(d_phase);
        _32fcbuf_in[i+1] += _32fcbuf_in[i];
        i++;
        d_phase = gr_complex(0,std::fmod(imag(d_phase) + 2 * GR_M_PI * d_cw_frequency / (float)d_samp_rate,2*GR_M_PI));
    }
}*/

void sfcw_radar_cc_impl::generate_pure_tone_samples(){
    for (size_t i=0; i<d_burst_len; i++){
        _32fc_samples[i] += d_pulse_amplitude*exp(d_phase);
        d_phase = gr_complex(0,std::fmod(imag(d_phase) + 2 * GR_M_PI * d_cw_frequency / (float)d_samp_rate,2*GR_M_PI));
    }
    fill_tx_buffer();   
}

void sfcw_radar_cc_impl::generate_chirp_samples(){
    float phase = 0;
    float f_inst = -d_chirp_bandwidth/2;
    float dt = 1/(float)d_samp_rate;
    for (size_t i=0; i<d_burst_len;i++){
        f_inst = -d_chirp_bandwidth/2 + d_chirp_bandwidth*i/(d_burst_len);
        phase = phase + 2 * M_PI * f_inst * dt;
        _32fc_samples[i] = d_pulse_amplitude * std::exp(std::complex<float>(0,phase));
    }
    fill_tx_buffer();   
}

void sfcw_radar_cc_impl::fill_tx_buffer(){
    if(NUM_TX_CHANNELS == 1){
        memcpy(_32fcbuf_in, _32fc_samples, d_burst_len*sizeof(gr_complex));
    }else if(NUM_TX_CHANNELS == 2){
        for (size_t i=0; i<d_burst_len; i++){
            _32fcbuf_in[2*i] = _32fc_samples[i];
            _32fcbuf_in[2*i + 1] = _32fc_samples[i];
        }
    }
    volk_32f_s32f_convert_16i(_16icbuf_in, reinterpret_cast<float const *>(_32fcbuf_in),
                            SCALING_FACTOR, 2*NUM_TX_CHANNELS*d_burst_len);
}

/*void sfcw_radar_cc_impl::generate_chirp_samples(){
    float phase = 0;
    float f_inst = -d_chirp_bandwidth/2;
    float dt = 1/(float)d_samp_rate;
    int _32fcbuf_in_index = 0;
    memset(_32fcbuf_in,0,d_burst_len*NUM_TX_CHANNELS*sizeof(gr_complex));
    for (size_t i=0; i<d_burst_len;i++){
        f_inst = -d_chirp_bandwidth/2 + d_chirp_bandwidth*i/(d_burst_len);
        phase = phase + 2 * M_PI * f_inst * dt;
        _32fcbuf_in[_32fcbuf_in_index] = d_pulse_amplitude * std::exp(std::complex<float>(0,phase));
        _32fcbuf_in[_32fcbuf_in_index+1] = _32fcbuf_in[_32fcbuf_in_index];
        _32fcbuf_in_index = _32fcbuf_in_index+2;
    }
}*/

void sfcw_radar_cc_impl::handle_scan_msg(const pmt::pmt_t& msg){
    std::cout << "received scan cmd" << std::endl;
    std::cout << pmt::cdr(msg) << std::endl;
    if ((pmt::to_long(pmt::cdr(msg)) == 1)){
        d_scan = true;
        d_continuous_scan_flag = false;
        d_effekt_mode = false; /* SCORA-FIX: tilbake til normal (med omstart) */
    }else if ((pmt::to_long(pmt::cdr(msg)) == 2)){
        d_scan = true;
        d_continuous_scan_flag = true;
        d_effekt_mode = false; /* SCORA-FIX: tilbake til normal (med omstart) */
    }else if ((pmt::to_long(pmt::cdr(msg)) == 3)){
        /* SCORA-FIX: effekt-modus. Kontinuerlig sending UTEN omstart, som originalen.
         * Kun for effektmaaling: lagrede data blir ugyldige etter 1-2 sweep. */
        d_scan = true;
        d_continuous_scan_flag = true;
        d_effekt_mode = true;
        std::cout << "##############################################################" << std::endl;
        std::cout << "# SCORA-FIX: EFFEKT-MODUS. Kontinuerlig sending uten omstart." << std::endl;
        std::cout << "# Lagrede data er IKKE gyldige. Kun for effektmaaling." << std::endl;
        std::cout << "##############################################################" << std::endl;
    }
}

/*
 * Our virtual destructor.
 */
sfcw_radar_cc_impl::~sfcw_radar_cc_impl() {
    volk_free(_16icbuf_in);
    volk_free(_16icbuf_out);
    volk_free(_32fcbuf_in);
    volk_free(_32fcbuf_out);
    _16icbuf_in = NULL;
    _16icbuf_out = NULL;
    _32fcbuf_in = NULL;
    _32fcbuf_out = NULL;
}

int sfcw_radar_cc_impl::work(int noutput_items,
                                  gr_vector_const_void_star& input_items,
                                  gr_vector_void_star& output_items)
{
    /**
     * Pointer to output
     * */
    gr_complex **out = reinterpret_cast<gr_complex **>(&output_items[0]);

    if(d_scan == true){
        /* SCORA-FIX: bladeRF ble aldri satt opp (f.eks. ikke funnet ved oppstart).
         * Stopp her i stedet for aa krasje. */
        if (!d_cfg_valid) {
            std::cerr << "SCORA-FIX: bladeRF ble ikke satt opp ved oppstart av flowgraphen. "
                      << "Sjekk USB (ta ut/inn ved behov) og start flowgraphen paa nytt." << std::endl;
            d_scan = false;
            d_continuous_scan_flag = false;
            return 0;
        }
        /* SCORA-FIX: omstart foer hvert sweep (ikke det foerste, enheten er fersk da),
         * og en kasserings-puls som tar oppstartsfeilen i stedet for steg 0.
         * Er enheten lukket etter en tidligere feil, startes den alltid paa nytt. */
        bool normal_reopen = d_fix_reopen && !d_effekt_mode && d_sweep_count > 0;
        bool need_reopen = normal_reopen || !bladeRF->is_open();
        if (need_reopen && reopen_device() != 0) {
            std::cerr << "SCORA-FIX: omstart feilet to ganger, sweepet hoppes over. "
                      << "Trykk scan paa nytt for aa proeve igjen. Feiler det igjen: "
                      << "ta ut/inn USB og start flowgraphen paa nytt." << std::endl;
            d_scan = false;
            d_continuous_scan_flag = false;
            return 0;
        }
        if ((d_fix_reopen && !d_effekt_mode) || need_reopen) {
            warmup_pulse();
        }
        d_sweep_count++;
        std::cout << "scanning..." << std::endl;
        begin = std::chrono::steady_clock::now();
        //add a new scan tag
        pmt::pmt_t new_scan_tag_key = pmt::string_to_symbol("newScan");
        pmt::pmt_t new_scan_tag_value = pmt::PMT_T;
        add_item_tag(0,nitems_written(0),new_scan_tag_key,new_scan_tag_value);

        //create step tag
        pmt::pmt_t new_freq_tag_key = pmt::string_to_symbol("step");
        // scan cmd received, start sweeping the bandwidth
        for (int i = 0; i < d_num_steps; i++){
            //add a step tag
            pmt::pmt_t new_freq_tag_value = pmt::from_uint64(i);
            add_item_tag(0,nitems_written(0)+i*d_recv_len,new_freq_tag_key,new_freq_tag_value);
            
            /**
             * Tune frequency to the next step
             * */
            bladeRF->tune_tx(i);
            bladeRF->tune_rx(i);

            /** 
             * convert floating point to fixed point and scale
             * input_items is gr_complex (2x float), for 2 TXs, so num_points is 2*2*d_burst_len
             * */
            //volk_32f_s32f_convert_16i(_16icbuf_in, reinterpret_cast<float const *>(_32fcbuf_in),
            //                SCALING_FACTOR, 2*NUM_TX_CHANNELS*d_burst_len);
            
            /**
             * Send a pulse and receive the echo
             * */
            bladeRF->pulse(d_ts_inc, d_ts_inc, _16icbuf_in, d_burst_len*NUM_TX_CHANNELS, _16icbuf_out, d_recv_len*NUM_RX_CHANNELS);

            /**
            * process received samples
            * */
            volk_16i_s32f_convert_32f(reinterpret_cast<float *>(_32fcbuf_out), _16icbuf_out,
                            SCALING_FACTOR, 2*NUM_RX_CHANNELS*d_recv_len);

            // we need to deinterleave the multiplex as we copy
            gr_complex const *deint_in = _32fcbuf_out;
            //gr_complex const *deint_in = _32fcbuf_in;

            //std::cout << "deinterleave" << std::endl;
            for (size_t i = 0; i < (d_recv_len); ++i) {
                for (size_t n = 0; n < NUM_RX_CHANNELS; ++n) {
                    memcpy(out[n]++, deint_in++, sizeof(gr_complex));
                }
            }
        }
        end = std::chrono::steady_clock::now();
        std::cout << "Time used = " << std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count() << "[µs]" << std::endl;
        if(d_continuous_scan_flag == false){
            d_scan = false;
        }
        bladeRF->write_stats_to_file();
    }else{
        return 0;
    }
    return d_num_steps*d_recv_len;
}

/* SCORA-FIX: lukk og aapne bladeRF, og sett opp alt paa nytt med lagret oppsett.
 * Feiler foerste forsoek, lukkes enheten ryddig, og det proeves en gang til etter 1 s. */
int sfcw_radar_cc_impl::reopen_device(){
    if (!d_cfg_valid) {
        std::cerr << "SCORA-FIX: ingen lagret oppsett, kan ikke starte paa nytt" << std::endl;
        return -1;
    }
    int status = reopen_once(1);
    if (status != 0) {
        std::cerr << "SCORA-FIX: omstart feilet, venter 1 s og proever igjen..." << std::endl;
        bladeRF->closeDevice();
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        status = reopen_once(2);
        if (status != 0) {
            bladeRF->closeDevice();
        }
    }
    return status;
}

int sfcw_radar_cc_impl::reopen_once(int attempt){
    using clk = std::chrono::steady_clock;
    auto ms = [](clk::time_point a, clk::time_point b) {
        return (long long)std::chrono::duration_cast<std::chrono::milliseconds>(b - a).count();
    };
    clk::time_point t0 = clk::now();
    std::cout << "SCORA-FIX: starter bladeRF paa nytt foer sweep " << d_sweep_count
              << (attempt > 1 ? " (forsoek 2)" : "") << "..." << std::endl;

    bladeRF->closeDevice(); /* skrur av kanalene foerst, se bladerf_device.cc */
    /* la USB roe seg foer enheten aapnes igjen */
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    clk::time_point t_close = clk::now();
    if (!bladeRF->openDevice()) {
        bladeRF->closeDevice();
        return -1;
    }
    clk::time_point t_open = clk::now();

    /* kopier, siden enable_channels/set_quick_tune tar ikke-const pekere */
    struct channel_config radar_tx = d_cfg_radar_tx;
    struct channel_config ref_tx = d_cfg_ref_tx;
    struct channel_config radar_rx = d_cfg_radar_rx;
    struct channel_config ref_rx = d_cfg_ref_rx;
    struct usb_buffer_config buf = d_cfg_buf;
    struct frequency_plan_config plan = d_cfg_plan;

    int status;
    if (NUM_TX_CHANNELS == 1) {
        status = bladeRF->enable_channels(&radar_tx, &radar_rx, nullptr, &ref_rx, &buf, d_cfg_biastee);
    } else {
        status = bladeRF->enable_channels(&radar_tx, &radar_rx, &ref_tx, &ref_rx, &buf, d_cfg_biastee);
    }
    if (status != 0) {
        std::cerr << "SCORA-FIX: enable_channels feilet ved omstart" << std::endl;
        return status;
    }
    clk::time_point t_chan = clk::now();

    /* SCORA_FIX_REUSE_QT=1: behold frekvenslista fra forrige gang i stedet for aa regne den ut paa nytt */
    bool reused_qt = d_fix_reuse_qt && bladeRF->has_quick_tune(d_cfg_plan.num_steps);
    if (!reused_qt) {
        status = bladeRF->set_quick_tune(&plan);
        if (status != 0) {
            std::cerr << "SCORA-FIX: set_quick_tune feilet ved omstart" << std::endl;
            return status;
        }
    }
    clk::time_point t_qt = clk::now();

    /* SCORA-FIX: skru paa strommene naa, rett foer kasserings-pulsen */
    if (d_fix_late_enable) {
        status = bladeRF->start_streams();
        if (status != 0) {
            std::cerr << "SCORA-FIX: klarte ikke skru paa strommene ved omstart" << std::endl;
            return status;
        }
    }
    clk::time_point t_on = clk::now();
    bladeRF->set_tx_compensation(d_fix_comp); /* nullstiller ogsaa pulstelleren */

    std::cout << "SCORA-FIX: omstart ferdig (" << ms(t0, t_on) << " ms: lukk+pause " << ms(t0, t_close)
              << ", aapne " << ms(t_close, t_open) << ", kanaler " << ms(t_open, t_chan)
              << ", frekvensliste " << ms(t_chan, t_qt) << (reused_qt ? " (gjenbrukt)" : "")
              << ", strommer paa " << ms(t_qt, t_on)
              << ")" << std::endl;
    return 0;
}

/* SCORA-FIX: en puls som ikke lagres. Tar oppstartsfeilen (Transfer timed out) */
void sfcw_radar_cc_impl::warmup_pulse(){
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    bladeRF->tune_tx(0);
    bladeRF->tune_rx(0);
    /* Full timeout (2000 ms) med vilje: kasserings-pulsen maa vente ut oppstartsfeilen,
     * ellers treffer feilen steg 0 i sweepet (testet 11.11.2026 med 300 ms). */
    bladeRF->pulse(d_ts_inc, d_ts_inc, _16icbuf_in, d_burst_len*NUM_TX_CHANNELS, _16icbuf_out, d_recv_len*NUM_RX_CHANNELS);
    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
    std::cout << "SCORA-FIX: kasserings-puls ("
              << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count()
              << " ms)" << std::endl;
}

int sfcw_radar_cc_impl::set_radar_tx_gain(bladerf_gain gain){
    d_cfg_radar_tx.gain = gain; /* SCORA-FIX: husk ny gain til neste omstart */
    int status = bladeRF->set_gain(gain, RADAR_TX);
    return status;
}

int sfcw_radar_cc_impl::set_ref_tx_gain(bladerf_gain gain){
    d_cfg_ref_tx.gain = gain; /* SCORA-FIX */
    int status = bladeRF->set_gain(gain, REF_TX);
    return status;
}

int sfcw_radar_cc_impl::set_radar_rx_gain(bladerf_gain gain){
    d_cfg_radar_rx.gain = gain; /* SCORA-FIX */
    int status = bladeRF->set_gain(gain, RADAR_RX);
    return status;
}

int sfcw_radar_cc_impl::set_ref_rx_gain(bladerf_gain gain){
    d_cfg_ref_rx.gain = gain; /* SCORA-FIX */
    int status = bladeRF->set_gain(gain, REF_RX);
    return status;
}

} /* namespace sfcwRadar */
} /* namespace gr */
