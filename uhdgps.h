#ifndef UHDGPS_H
#define UHDGPS_H

#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <signal.h>
#include <pthread.h>
#include <uhd.h>
#include "gpssim.h"

#define TX_FREQUENCY      1575420000.0
// bladeGPS uses 2.6 Msps, but some USRP devices cannot produce exactly
// 2.6 Msps, so uhdgps uses 2.5 Msps. gpssim.c derives its sample period
// from TX_SAMPLERATE, so the generator needs no change.
#define TX_SAMPLERATE     2500000
#define TX_BANDWIDTH      2500000.0
#define TX_GAIN           0         // default -a value, dB above the minimum
#define TX_CHANNEL        0
#define TX_ANTENNA        "TX/RX"

#define TX_FREQ_TOLERANCE 1.0       // Hz, max |actual - requested| frequency
#define LO_LOCK_TIMEOUT_S 1.0       // wait for lo_locked after tuning

#define NUM_IQ_SAMPLES     (TX_SAMPLERATE / 10)  // 0.1 s = 250000 samples
#define FIFO_LENGTH        (NUM_IQ_SAMPLES * 2)
#define SAMPLES_PER_BUFFER (32 * 1024)
#define SEND_TIMEOUT_S     1.0
#define WAIT_TIMEOUT_MS    100      // pthread_cond_timedwait period

// Interactive mode directions
#define UNDEF 0
#define NORTH 1
#define SOUTH 2
#define EAST  3
#define WEST  4
#define UP    5
#define DOWN  6
// Interactive keys
#define NORTH_KEY 'w'
#define SOUTH_KEY 's'
#define EAST_KEY  'd'
#define WEST_KEY  'a'
#define UP_KEY    'e'
#define DOWN_KEY  'q'
// Interactive motion
#define MAX_VEL 2.7 // 2.77 m/s = 10 km/h
#define DEL_VEL 0.2

typedef struct {
	char navfile[MAX_CHAR];
	char almfile[MAX_CHAR];
	char umfile[MAX_CHAR];
	int staticLocationMode;
	int nmeaGGA;
	int iduration;
	int verb;
	gpstime_t g0;
	double llh[3];
	int interactive;
	int timeoverwrite;
	int iono_enable;
	int tropo_enable;
	double elvmask;
	int path_loss_enable;
} option_t;

typedef struct {
	pthread_t thread;
	pthread_mutex_t lock;
	//int error;

	uhd_usrp_handle usrp;
	uhd_tx_streamer_handle streamer;
	uhd_tx_metadata_handle md_sob;   // start_of_burst = true
	uhd_tx_metadata_handle md_cont;  // no flags
	uhd_tx_metadata_handle md_eob;   // end_of_burst = true
	size_t max_num_samps;
	int16_t *buffer;
} tx_t;

typedef struct {
	pthread_t thread;
	pthread_mutex_t lock;
	//int error;

	int ready;
	pthread_cond_t initialization_done;
} gps_t;

typedef struct {
	option_t opt;

	tx_t tx;
	gps_t gps;

	int status;
	bool finished;
	int16_t *fifo;
	long head, tail;
	size_t sample_length;

	pthread_cond_t fifo_read_ready;
	pthread_cond_t fifo_write_ready;

	double time;

	// Async monitor thread (underflow / sequence error reports)
	pthread_t async_thread;
	uhd_async_metadata_handle async_md;
	unsigned long underflow_count;
	unsigned long seq_error_count;
	volatile bool tx_done;  // set by the TX thread; stops the async thread
} sim_t;

// Set by the SIGINT/SIGTERM handler and by the TX thread on a fatal error.
// Defined in uhdgps.c, checked by gps_task in gpssim.c.
extern volatile sig_atomic_t stop_requested;

extern void *gps_task(void *arg);
extern int is_fifo_write_ready(sim_t *s);

#endif
