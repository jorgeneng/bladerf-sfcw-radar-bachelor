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
 *   TX-kompensasjon: hver puls planlegges (komp x pulsnummer) samples senere,
 *   slik at den kjente TX-driften (ca. 2 samples per puls ved burst_len 1024)
 *   ikke hoper seg opp. Endringer er merket med "SCORA-FIX".
 * SCORA-FIX (19.11.2026): ryddig lukking (kanaler av foer close) og mulighet for
 *   aa skru paa strommene til slutt (set_defer_enable / start_streams).
 *   RX-strommen kan settes opp etter at RX-kanalene er paa (set_rx_sync_last).
 */

#ifndef BLADERF_DEVICE_H
#define BLADERF_DEVICE_H

#include <string>
#include <libbladeRF.h> 
#include <volk/volk.h>
#include <atomic>  
#include <fstream>  

/**
 * configuration of TX/RX channel
 * */
struct channel_config {
    bladerf_channel channel; /**< channel*/
    unsigned int frequency; /**< LO frequency in Hz*/
    unsigned int bandwidth; /**< channel bandwidth*/
    unsigned int samplerate; /**< sampling rate in Hz*/
    bladerf_gain gain; /**< channel gain*/
    bladerf_gain_mode gain_mode = BLADERF_GAIN_MANUAL; /**< gain mode, only necessary for RX channels*/
};

/**
 * struct to store quick tune parameters
 * */
struct bladerf_quick_tune_info{
    bladerf_frequency freq; /**< frequency in Hz*/
    bladerf_quick_tune quick_tune; /**< quick retune parameters*/
};

/**
 * configurations of USB buffer
 * */
struct usb_buffer_config{
    size_t num_buffers; /**< The number of buffers to use in the underlying data stream*/
    size_t buffer_size; /**< The size of the underlying stream buffers, in samples. This value must be a multiple of 1024. Note that samples are only transferred when a buffer of this size is filled*/
    size_t num_transfers; /**< The number of active USB transfers that may be in-flight at any given time. If unsure of what to use here, try values of 4, 8, or 16*/
};

/**
 * configurations of the frequency steps
 * */
struct frequency_plan_config{
    bladerf_frequency start_freq; /**< start frequency in Hz*/
    int num_steps; /**< number of frequency steps*/
    bladerf_frequency step_size; /**< steps size in Hz, defines the gap between two consecutive frequencies*/
};

/**
 * This class setups the bladeRF 2.0 device as a radar, and provides functions to control the behaviours
 * */
class BladerfDevice {
public:

    /**
     * Class Constructor
     * The Constructor only initilize TX and RX metadata.
     * To open and initilize the attached device, @see openDevice() and @see enable_rx_channels()
     * */
    BladerfDevice(); 
    
    /**
     * Class destructor
     * close device if it was opened
     * @see closeDevice()
     * */
    ~BladerfDevice(); 

    /**
     * Open bladeRF 2.0 device, if success, set tunning mode to BLADERF_TUNING_MODE_FPGA
     * @return true if bladeRF 2.0 is successfully opened
     * */
    bool openDevice(); 

    /**
     * Close opened device
     * Set device pointer to nullptr
     * */
    void closeDevice();
    
    /**
     * Configure and enable the RX channels of the bladeRF 2.0 device.
     * Configure the frequency, gain, bandwidth, gain mode and sampling rate of the specified RX channels
     * The function also enable biastee of RX channel for receiving radar echos if enable_biastee is set during class construction
     * @note User can enable only one RX channel to receive radar echos by setting ref_rx_config to nullptr
     *
     * @param ref_rx_config     RX channel configurations for receiving reference signals. Set it to nullptr if no reference RX is required
     * @param radar_rx_config   RX channel configurations for receiving radar echos
     * @param buf_config        USB buffer configurations
     * @param enable_biastee    Whether biastees of TX (BT-100 power amplifier) and RX (BT-200 LNA) are connected. 
     * return 0 if success
     * */
    int enable_rx_channels(struct channel_config *ref_rx_config, struct channel_config *radar_rx_config, struct usb_buffer_config *buf_config, bool enable_biastee);
    
    /**
     * Configure and enable the TX channels of the bladeRF 2.0 device.
     * Configure the frequency, gain, bandwidth and sampling rate of the specified TX channels 
     * The TX channels are configured to use SC16 Q11 samples *with* metadata
     * The biastee of the TX channel for transmitting radar pulses is enabled if enable_biastee is set during class construction
     * @note User can enable only one TX channel to transmit radar pulse by setting ref_tx_config to nullptr
     *
     * @param ref_tx_config     TX channel configurations for transmitting reference signals. Set it to nullptr if no reference TX is required
     * @param radar_tx_config   TX channel configurations for transmitting radar pulses.
     * @param buf_config        USB buffer configurations
     * @param enable_biastee    Whether biastees of TX (BT-100 power amplifier) and RX (BT-200 LNA) are connected. 
     * @return 0 if success
     * */
    int enable_tx_channels(struct channel_config *ref_tx_config, struct channel_config *radar_tx_config, struct usb_buffer_config *buf_config, bool enable_biastee);

    /**
     * Configure and enable TX and RX channels. It essentially call @see enable_rx_channels(), and @see enable_tx_channels() sequentially.
     * ref_tx_config must be provided when using two TX channels, otherwise set ref_tx_config as nullptr (only enable radar TX channel)
     * ref_rx_config must be provided when using two RX channels, otherwise set ref_rx_config as nullptr (only enable radar RX channel)
     * @param radar_tx_config   TX channel configurations for transmitting radar pulses
     * @param radar_rx_config   RX channel configurations for receiving radar echos
     * @param ref_tx_config     TX channel configurations for transmitting reference signals. Set it to nullptr if no reference tx is needed
     * @param ref_rx_config     RX channel configurations for receiving reference signals. Set it to nullptr if no reference rx is needed
     * @param buf_config        USB buffer configurations
     * @param enable_biastee    Whether biastees of TX (BT-100 power amplifier) and RX (BT-200 LNA) are connected. 
     * @return 0 if success.
     * */
    int enable_channels(struct channel_config *radar_tx_config, struct channel_config *radar_rx_config, 
            struct channel_config *ref_tx_config, struct channel_config *ref_rx_config, 
            struct usb_buffer_config *buf_config, bool enable_biastee);
    
    /**
     * set quick tune to provide faster frequency re-tuning.
     * This function gets tuning parameters of TX and RX channels for each frequency step, and store them into d_quick_tunes_tx and d_quick_tunes_rx, respectively.
     * @param frequency_plan    Configurations of the frequency plan, including start frequency, num steps and step size
     * @return 0 if success
     * */
    int set_quick_tune(struct frequency_plan_config *frequency_plan);

    /**
     * Tune RX channels to the specified frequency immediately
     * @note, call this function only after @see set_quick_tune() is called
     * @param freq_index    Index to specify the tuning frequency. It should be smaller than num_steps as specified by frequency_plan
     * @retune 0 if success
     * */
    int tune_rx(int freq_index);
    
    /**
     * Tune TX channels to the specified frequency immediately
     * @note, call this function only after @see set_quick_tune() is called
     * @param freq_index    Index to specify the tuning frequency. It should be smaller than num_steps as specified by frequency_plan
     * @retune 0 if success
     * */
    int tune_tx(int freq_index);
    
    /**
     * Create send and recv threads, schedule transmitting and receiving at the same time stamp
     * @param d_ts_inc_send             The transmitting will be scheduled d_ts_inc_send ms in the future 
     * @param d_ts_inc_recv             The receiving will be scheduled d_ts_inc_recv ms in the future 
     * @param samples_to_send           a pointer of the buffer that stores samples to send
     * @param num_samples_to_send       number of samples to send
     * @param[out] rec_buf              a ponter of the buffer to store the received samples
     * @param num_samples_to_recv       number of samples to receive
     * @return 0 if success
     * */
    int pulse(float d_ts_inc_send, float d_ts_inc_recv, int16_t *samples_to_send, unsigned int num_samples_to_send, int16_t *rec_buf, unsigned int num_samples_to_recv);

    /**
     * SCORA-FIX: sett TX-kompensasjon i samples per puls (0 = av).
     * Puls nr. n sendes (comp_per_pulse x n) samples senere enn originalen.
     * Pulstelleren starter paa 0 naar enheten opprettes (oppstart av flowgraphen).
     * */
    void set_tx_compensation(double comp_per_pulse);

    /**
     * SCORA-FIX: sett timeout for mottak (standard 2000 ms). Brukes kortere for kasserings-pulsen.
     * */
    void set_rx_timeout(unsigned int ms);

    /**
     * SCORA-FIX: true hvis quick tune-tabellene finnes for dette antallet steg
     * */
    bool has_quick_tune(int num_steps);

    /**
     * SCORA-FIX (19.11.2026): utsett paaskruing av TX/RX-strommene.
     * Naar dette er satt, setter enable_channels() opp kanalene men skrur dem IKKE paa.
     * Da maa start_streams() kalles etterpaa (etter set_quick_tune), rett foer foerste puls.
     * */
    void set_defer_enable(bool defer);

    /**
     * SCORA-FIX: skru paa RX- og TX-kanalene som enable_channels() satte opp
     * @return 0 if success
     * */
    int start_streams();

    /**
     * SCORA-FIX: skru av alle kanaler som er paa (TX foerst, saa RX). Feil ignoreres.
     * */
    void stop_streams();

    /**
     * SCORA-FIX: true hvis enheten er aapen
     * */
    bool is_open();

    /**
     * SCORA-FIX (19.11.2026): sett opp RX-strommen (bladerf_sync_config) foerst
     * etter at begge RX-kanalene er skrudd paa. Hindrer at libbladeRF stopper/starter
     * en RX-strom med USB-overfoeringer underveis naar REF_RX skrus paa.
     * */
    void set_rx_sync_last(bool last);

    /**
     * Getters
     * @return the pointer to the device handler 
     * */
    struct bladerf* get_device_handler();

    /**
     * setters
     * @param gain  The expected gain
     * @param ch    The channel to apply the gain
     * @return 0 if success
     * */
    int set_gain(bladerf_gain gain, bladerf_channel ch);
    
    /**
     * Helper function to write the current stats to the log file.
     * */
    void write_stats_to_file(); 

protected:
    struct bladerf_devinfo dev_info; /**< struct to store the device information*/
    bladerf* device; /**< Pointer to the BladeRF device */
    const unsigned int timeout_ms = 2000; /**< timeout in ms for USB communication*/

    /**
     * variables to save the sfcw frequency plan
     * */
    bladerf_frequency d_start_freq;
    bladerf_frequency d_step_size;
    int d_num_steps = 0;
    
    /**
     * variables to save the quick retune parameters of each frequency step 
     * */
    struct bladerf_quick_tune_info *d_quick_tunes_tx = nullptr;
    struct bladerf_quick_tune_info *d_quick_tunes_rx = nullptr;
    
    /**
     * Tx and Rx metadata
     * */
    struct bladerf_metadata d_rx_meta;
    struct bladerf_metadata d_tx_meta;

    /**
     * Pointers to Tx and Rx buffers
     * */
    int16_t *_16icbuf_in = nullptr;              /**< raw samples to bladeRF */
    unsigned int _16icbuf_in_num_samples;           /**< number of samples in the buffer pointed by _16icbuf_in*/

    int16_t *_16icbuf_out = nullptr;              /**< raw samples from bladeRF */
    unsigned int _16icbuf_out_num_samples;          /**< number of samples to receive*/

    /**
     * SCORA-FIX: TX-kompensasjon
     * */
    double d_tx_comp_per_pulse = 0.0;   /**< samples per puls, 0 = av */
    uint64_t d_pulse_count = 0;         /**< antall pulser siden oppstart */
    unsigned int d_rx_timeout_ms = 2000; /**< SCORA-FIX: timeout for mottak */

    /**
     * SCORA-FIX (19.11.2026): hvilke kanaler som er satt opp, og hvilke som er paa
     * */
    bool d_defer_enable = false;
    bladerf_channel d_ch_radar_rx = BLADERF_CHANNEL_RX(0);
    bladerf_channel d_ch_ref_rx = BLADERF_CHANNEL_RX(1);
    bladerf_channel d_ch_radar_tx = BLADERF_CHANNEL_TX(0);
    bladerf_channel d_ch_ref_tx = BLADERF_CHANNEL_TX(1);
    bool d_has_ref_rx = false;
    bool d_has_ref_tx = false;
    bool d_on_radar_rx = false;
    bool d_on_ref_rx = false;
    bool d_on_radar_tx = false;
    bool d_on_ref_tx = false;

    /**
     * SCORA-FIX (19.11.2026): RX-strommen settes opp etter at RX-kanalene er paa
     * */
    bool d_rx_sync_last = false;
    bool d_rx_sync_pending = false;
    bladerf_channel_layout d_rx_layout = BLADERF_RX_X2;
    struct usb_buffer_config d_rx_buf = {8, 2048, 4};

    /**
     * SCORA-FIX: kjoer bladerf_sync_config for RX med lagret oppsett
     * @return 0 if success
     * */
    int config_rx_sync();

    /**
     * Setup given channel
     * @param c     Configurations of the specified channel
     * return 0 if the specified channel is set
     * */
    int configure_channel(struct channel_config *c);
    
    /**
     * Transmit samples at the timestamp specified by d_tx_meta.timestamp
     * @note before call this function, make sure that _16icbuf_in and _16icbuf_in_num_samples are correctly set
     * */
    void send();

    /**
     * Receive samples at the timestamp specified by d_rx_meta.timestamp
     * @note before call this function, make sure that _16icbuf_out and _16icbuf_out_num_samples are correctly set
     * */
    void recv();

    // Atomic counters for thread-safe updates
    std::atomic<int> m_send_failures=0;
    std::atomic<int> m_recv_failures=0;
    std::atomic<int> m_recv_overrun=0;
    std::atomic<int> m_tune_events=0;

    float d_tuning_time=0;
    float d_pulse_time=0;

    // File stream for logging
    std::ofstream m_log_file;
    std::string m_log_filename = "radar_stats.log"; // Default log filename
};

#endif // BLADERF_DEVICE_H
