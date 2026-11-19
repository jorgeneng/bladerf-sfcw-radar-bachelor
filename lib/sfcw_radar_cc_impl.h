/* -*- c++ -*- */
/*
 * Author: Hui HUANG
 * Email: hui.huang@uni.lu
 * Date: 04/2025
 *
 * Copyright 2025 SnT.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_SFCWRADAR_SFCW_RADAR_CC_IMPL_H
#define INCLUDED_SFCWRADAR_SFCW_RADAR_CC_IMPL_H
/**
 * Use 2 TXs and 2 RXs
 * */
#define NUM_TX_CHANNELS 2
#define NUM_RX_CHANNELS 2

#define RADAR_TX BLADERF_CHANNEL_TX(0) /**< TX 0 will be used for transmitting radar pulse*/
#define RADAR_RX BLADERF_CHANNEL_RX(0) /**< RX 0 will be used for receiving radar echos*/
#define REF_TX BLADERF_CHANNEL_TX(1) /**< TX 1 will be used for transmitting referece signal*/
#define REF_RX BLADERF_CHANNEL_RX(1) /**< RX 1 will be used for receiving reference signal*/

#include <gnuradio/sfcwRadar/sfcw_radar_cc.h>
#include <libbladeRF.h>
#include <chrono>
#include <random>
#include "bladerf_device.h"

namespace gr {
namespace sfcwRadar {

class sfcw_radar_cc_impl : public sfcw_radar_cc
{
private:

    /**
     * Pointer to the BladerfDevice instance
     * */
    BladerfDevice *bladeRF; 
    const unsigned int timeout_ms = 2000;
    
    /**
     * Amplitude of each subpulse
     * */
    float d_pulse_amplitude;
    
    /**
     * single tone baseband signal
     * */
    float d_cw_frequency;
    gr_complex d_phase = 0; /**< initial phase*/
    
    /**
     * chirp waveform
     * */
    bool d_isChirp; /**< set true if using chirp as the waveform*/
    float d_chirp_bandwidth; /**< in Hz*/

    /**
     * sampling rate in Hz
     * */
    int d_samp_rate;

    /**
     * number of frequency steps
     * */
    int d_num_steps;

    /**
     * number of complex samples to transmit at each frequency step
     * */
    size_t d_burst_len; 

    /**
     * number of complex samples to receive at each frequency step
     * It is prefer to set d_recv_len > d_burst_len when using chirp pulse
     * */
    size_t d_recv_len;

    /**
     * FPGA time steps to wait for transmission and reception after frequency tunning finished
     * */
    uint64_t d_ts_inc;

    /**
     * Change these flags upon reception of messages
     * d_scan = true && d_continuous_scan_flag = true. scan continousely
     * d_scan = true && d_continuous_scan_flag = false. scan only once
     * otherwise standby
     * */
    bool d_scan = false;
    bool d_continuous_scan_flag = false;

    /**
     * Preserved for store gps
     * */
    float d_gps_x = 0;
    float d_gps_y = 0;

    
    int16_t *_16icbuf_in;              /**< raw samples to bladeRF */
    gr_complex *_32fcbuf_in;           /**< buffer to store generated samples for transmission */ 
    
    int16_t *_16icbuf_out;              /**< raw samples from bladeRF */
    gr_complex *_32fcbuf_out;           /**< buffer to store raw samples in 32 float*/

    gr_complex *_32fc_samples;          /**< buffer to store pulse samples in 32 float, the size is equal to d_burst_len*sizeof(gr_complex)*/

    /* Scaling factor used when converting from int16_t to float */
    const float SCALING_FACTOR = 2048.0f; 
    
    /**
     * timer to record time consumption for A scan
     * */
    std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();

    /**
     * set d_scan to true when a "scan" message is received
     * */
    void handle_scan_msg(const pmt::pmt_t& msg);
    
    /**
     * Initialise _16icbuf_in, _32fcbuf_in, _16icbuf_out, _32fcbuf_out and _32fc_samples
     * The size of _16icbuf_in: 2 * NUM_TX_CHANNELS * d_burst_len * sizeof(int16_t)
     * The size of _16icbuf_out: 2 * NUM_TX_CHANNELS * d_recv_len * sizeof(int16_t)
     * The size of _32fcbuf_in: NUM_TX_CHANNELS * d_burst_len * sizeof(gr_complex)
     * The size of _32fcbuf_out: NUM_TX_CHANNELS * d_recv_len * sizeof(gr_complex)
     * The size of _32fc_samples: d_burst_len * sizeof(gr_complex)
     * Then pulse samples are generated and stored to _32fc_samples, based on the choice of waveform
     * @see fill_tx_buffer() is called after that
     * */
    void init_sample_buffers();
    
    /**
     * Generate single tone samples, and store them to _32fc_samples
     * The samples to be transmitted via the two TX channels are interleaved
     * */
    void generate_pure_tone_samples();
    //void generate_cw_samples();
    
    /**
     * Generate chirp samples, and store them to _32fc_samples
     * The chirp is defined by d_chirp_bandwidth, d_burst_len and d_samp_rate 
     * The amplitude is defined by d_pulse_amplitude
     * The samples to be transmitted via the two TX channels are interleaved
     * */
    void generate_chirp_samples();

    /**
     * Copy the content in _32fc_samples to _32fcbuf_in.
     * If NUM_TX_CHANNELS = 2, the size of _32fcbuf_in is twice as _32fc_samples. The content will be interleaved. 
     * e.g., _32fcbuf_in[2*i] = _32fcbuf_in[2*i+1] = _32fc_samples
     * Finally convert _32fcbuf_in to _16icbuf_in
     * */
    void fill_tx_buffer();

    /**
     * SCORA-FIX: lagret oppsett og tilstand for omstart foer hvert sweep
     * */
    struct channel_config d_cfg_radar_tx;
    struct channel_config d_cfg_ref_tx;
    struct channel_config d_cfg_radar_rx;
    struct channel_config d_cfg_ref_rx;
    struct usb_buffer_config d_cfg_buf;
    struct frequency_plan_config d_cfg_plan;
    bool d_cfg_biastee = false;
    bool d_cfg_valid = false;
    bool d_fix_reopen = true;   /**< SCORA_FIX_REOPEN */
    double d_fix_comp = 2.0;    /**< SCORA_FIX_COMP, samples per puls */
    bool d_fix_reuse_qt = false; /**< SCORA_FIX_REUSE_QT */
    int d_sweep_count = 0;      /**< antall sweep siden oppstart */
    bool d_effekt_mode = false; /**< scan-melding 3: kontinuerlig uten omstart (effektmaaling) */
    bool d_fix_late_enable = true; /**< SCORA_FIX_LATE_ENABLE: skru paa strommene etter frekvenslisten */
    bool d_fix_rx_sync_last = true; /**< SCORA_FIX_RX_SYNC_LAST: RX-strom settes opp etter RX-kanalene */

    /**
     * SCORA-FIX: lukk og aapne bladeRF, sett opp kanaler og quick tune paa nytt.
     * Proever to ganger (med 1 s pause) foer den gir opp.
     * @return 0 if success
     * */
    int reopen_device();

    /**
     * SCORA-FIX: ett forsoek paa omstart (brukes av reopen_device)
     * @return 0 if success
     * */
    int reopen_once(int attempt);

    /**
     * SCORA-FIX: send og motta en puls som ikke lagres (tar oppstartsfeilen)
     * */
    void warmup_pulse();

public:
    /**
     * Class Constructor.
     * The jobs include:
     * 1. Initialise sample buffers @see init_sample_buffers()
     * 2. Create an instance of BladerfDevice, and set it to use two TX and two RXs, one pair for radar channel, one pair for reference channel
     * 3. Provide frequency plan to the device to enable quick tune functionality
     * @param start_freq        The start frequency of the frequency plan in Hz
     * @param num_steps         Number of frequency steps
     * @param step_size         The gap between two consecutive frequencies in Hz
     * @param samp_rate         Sampling rate in Hz
     * @param rx_gain           The gain of the radar RX channel
     * @param tx_gain           The gain of the radar TX channel
     * @param ref_gain          The gain of the reference TX and RX channel
     * @param enable_biastee    Set the flag if BT-100 and BT-200 are connected with radar TX and radar RX channels
     * @param burst_len         Number of samples per pulse
     * @param recv_buf_len      Number of samples to receive from one RX channel. Prefer to be bigger than burst_len
     * @param num_buffers       Number of buffers to use in the underlying data stream
     * @param buffer_size       The size of the underlying steam buffers, in samples. Must be a multiple of 1024. Samples are only transferred when a buffer of this size is filled.
     * @param num_transfers     The number of active USB transfers that may be in-flight at any given time
     * @param pulse_amplitude   The amplitude of the transmitted pulse
     * @param cw_frequency      The baseband frequency of the single tone pulse
     * @param isChirp           Set this when using chirp waveform
     * @param chirp_bandwidth   Bandiwdth of chirp
     * @param ts_inc_send       After each frequency tunning, wait ts_inc_send ms before transmitting radar pulse and receiving radar echo. 
     * @note that ts_inc_send depends on the processing power and the USB overhead of the host computer. It is recommand to be larger than 1.
     * */
    sfcw_radar_cc_impl(bladerf_frequency start_freq,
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
                            float ts_inc_send);
    ~sfcw_radar_cc_impl();
    
    /**
     * Set gain for radar TX channel
     * @param gain    The expected gain
     * @return 0 if success
     * */
    int set_radar_tx_gain(bladerf_gain gain);
    
    /**
     * Set gain for reference TX channel
     * @param gain    The expected gain
     * @return 0 if success
     * */
    int set_ref_tx_gain(bladerf_gain gain);
    
    /**
     * Set gain for radar RX channel
     * @param gain    The expected gain
     * @return 0 if success
     * */
    int set_radar_rx_gain(bladerf_gain gain);
    
    /**
     * Set gain for reference RX channel
     * @param gain    The expected gain
     * @return 0 if success
     * */
    int set_ref_rx_gain(bladerf_gain gain);

    /**
     * Sweep the frequency, send pulse and receive echos for each frequency step
     * Jobs include:
     * 1. add newScan tag at the begining of the SFCW pulse, and step tag at the begining of each subpulse
     * 2. tune LO of tx and rx channels to sweep the frequency
     * 3. control bladeRF device to send subpulse in _16icbuf_in and receive echos
     * 4. output received samples
     * @return d_num_steps*d_recv_len  number of samples per output port
     * */
    int work(int noutput_items,
             gr_vector_const_void_star& input_items,
             gr_vector_void_star& output_items);
};

} // namespace sfcwRadar
} // namespace gr

#endif /* INCLUDED_SFCWRADAR_SFCW_RADAR_CC_IMPL_H */
