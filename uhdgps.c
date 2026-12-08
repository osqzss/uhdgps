// uhdgps: real-time GPS L1 C/A signal generator for UHD devices (USRP).
// Ported from bladeGPS (https://github.com/osqzss/bladegps).

#define _GNU_SOURCE // pthread_tryjoin_np(), clock_gettime(), nanosleep()

#include "uhdgps.h"

#include <unistd.h>

#define ERRBUF_LEN 512

volatile sig_atomic_t stop_requested = 0;

static volatile int tx_failed = 0; // set by tx_task on a fatal send error

static void signal_handler(int sig)
{
	(void)sig;
	stop_requested = 1;
}

static int install_signal_handlers(void)
{
	struct sigaction sa;

	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = signal_handler;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0; // no SA_RESTART

	if (sigaction(SIGINT, &sa, NULL) != 0)
		return -1;
	if (sigaction(SIGTERM, &sa, NULL) != 0)
		return -1;

	return 0;
}

static void print_uhd_error(const char *what)
{
	char errbuf[ERRBUF_LEN];

	fflush(stdout); // keep stdout and stderr in order
	errbuf[0] = 0;
	uhd_get_last_error(errbuf, sizeof(errbuf));
	fprintf(stderr, "ERROR: %s: %s\n", what, errbuf);
}

// Absolute CLOCK_REALTIME deadline ms milliseconds from now,
// for pthread_cond_timedwait().
static void deadline_after_ms(struct timespec *ts, long ms)
{
	clock_gettime(CLOCK_REALTIME, ts);
	ts->tv_sec += ms / 1000;
	ts->tv_nsec += (ms % 1000) * 1000000L;
	if (ts->tv_nsec >= 1000000000L) {
		ts->tv_sec += 1;
		ts->tv_nsec -= 1000000000L;
	}
}

static void sleep_ms(long ms)
{
	struct timespec ts;

	ts.tv_sec = ms / 1000;
	ts.tv_nsec = (ms % 1000) * 1000000L;
	nanosleep(&ts, NULL);
}

void init_sim(sim_t *s)
{
	s->tx.usrp = NULL;
	s->tx.streamer = NULL;
	s->tx.md_sob = NULL;
	s->tx.md_cont = NULL;
	s->tx.md_eob = NULL;
	s->tx.max_num_samps = 0;
	s->tx.buffer = NULL;
	pthread_mutex_init(&(s->tx.lock), NULL);
	//s->tx.error = 0;

	pthread_mutex_init(&(s->gps.lock), NULL);
	//s->gps.error = 0;
	s->gps.ready = 0;
	pthread_cond_init(&(s->gps.initialization_done), NULL);

	s->status = 0;
	s->finished = false;
	s->fifo = NULL;
	s->head = 0;
	s->tail = 0;
	s->sample_length = 0;

	pthread_cond_init(&(s->fifo_write_ready), NULL);
	pthread_cond_init(&(s->fifo_read_ready), NULL);

	s->time = 0.0;

	s->async_md = NULL;
	s->underflow_count = 0;
	s->seq_error_count = 0;
	s->tx_done = false;
}

size_t get_sample_length(sim_t *s)
{
	long length;

	length = s->head - s->tail;
	if (length < 0)
		length += FIFO_LENGTH;

	return((size_t)length);
}

size_t fifo_read(int16_t *buffer, size_t samples, sim_t *s)
{
	size_t length;
	size_t samples_remaining;
	int16_t *buffer_current = buffer;

	length = get_sample_length(s);

	if (length < samples)
		samples = length;

	length = samples; // return value

	samples_remaining = FIFO_LENGTH - s->tail;

	if (samples > samples_remaining) {
		memcpy(buffer_current, &(s->fifo[s->tail * 2]), samples_remaining * sizeof(int16_t) * 2);
		s->tail = 0;
		buffer_current += samples_remaining * 2;
		samples -= samples_remaining;
	}

	memcpy(buffer_current, &(s->fifo[s->tail * 2]), samples * sizeof(int16_t) * 2);
	s->tail += (long)samples;
	if (s->tail >= FIFO_LENGTH)
		s->tail -= FIFO_LENGTH;

	return(length);
}

int is_fifo_write_ready(sim_t *s)
{
	int status = 0;

	s->sample_length = get_sample_length(s);
	if (s->sample_length < NUM_IQ_SAMPLES)
		status = 1;

	return(status);
}

// Send nsamps I/Q samples, looping until the streamer has accepted all of
// them. *md is the metadata for the next packet; it becomes md_cont once
// anything has been sent. Returns 0 on success, -1 on a fatal error.
static int send_samples(sim_t *s, const int16_t *buf, size_t nsamps,
	uhd_tx_metadata_handle **md)
{
	size_t sent;
	const void *buffs[1];

	while (nsamps > 0) {
		buffs[0] = buf;
		sent = 0;

		if (uhd_tx_streamer_send(s->tx.streamer, buffs, nsamps, *md,
			SEND_TIMEOUT_S, &sent) != UHD_ERROR_NONE) {
			print_uhd_error("TX send failed");
			return -1;
		}

		if (sent == 0) {
			fprintf(stderr, "ERROR: TX send timed out.\n");
			return -1;
		}

		*md = &(s->tx.md_cont);
		buf += 2 * sent;
		nsamps -= sent;
	}

	return 0;
}

void *tx_task(void *arg)
{
	sim_t *s = (sim_t *)arg;
	size_t samples_populated;
	size_t i;
	uhd_tx_metadata_handle *md = &(s->tx.md_sob);
	bool sent_any = false;
	bool last = false;
	struct timespec ts;

	while (!last) {
		int16_t *tx_buffer_current = s->tx.buffer;
		size_t buffer_samples_remaining = SAMPLES_PER_BUFFER;
		size_t nsamps;

		while (buffer_samples_remaining > 0) {

			pthread_mutex_lock(&(s->gps.lock));
			// Timed wait: gps_task sets s->finished and signals without
			// holding the lock, so a plain wait could miss the wakeup.
			while (get_sample_length(s) == 0 && !s->finished)
			{
				deadline_after_ms(&ts, WAIT_TIMEOUT_MS);
				pthread_cond_timedwait(&(s->fifo_read_ready), &(s->gps.lock), &ts);
			}

			if (get_sample_length(s) == 0) {
				// Generator finished and the FIFO is empty.
				pthread_mutex_unlock(&(s->gps.lock));
				last = true;
				break;
			}

			samples_populated = fifo_read(tx_buffer_current,
				buffer_samples_remaining,
				s);
			pthread_mutex_unlock(&(s->gps.lock));

			pthread_cond_signal(&(s->fifo_write_ready));

			// Advance the buffer pointer.
			buffer_samples_remaining -= samples_populated;
			tx_buffer_current += (2 * samples_populated);
		}

		nsamps = SAMPLES_PER_BUFFER - buffer_samples_remaining;

		// After a fatal error keep draining the FIFO (without sending) so
		// that gps_task cannot block in its FIFO write wait. It sees
		// stop_requested and finishes.
		if (tx_failed || nsamps == 0)
			continue;

		// gpssim.c produces SC16_Q11-scaled samples in [-2048, 2047].
		// Scale to the full sc16 range so the DAC sees the same relative
		// backoff as on bladeRF.
		for (i = 0; i < 2 * nsamps; i++)
			s->tx.buffer[i] = (int16_t)(s->tx.buffer[i] * 16);

		if (send_samples(s, s->tx.buffer, nsamps, &md) != 0) {
			tx_failed = 1;
			stop_requested = 1;
		}
		else
			sent_any = true;
	}

	// End of burst
	if (sent_any && !tx_failed) {
		const void *buffs[1];
		size_t sent = 0;

		buffs[0] = s->tx.buffer;
		if (uhd_tx_streamer_send(s->tx.streamer, buffs, 0, &(s->tx.md_eob),
			SEND_TIMEOUT_S, &sent) != UHD_ERROR_NONE)
			print_uhd_error("Failed to send end of burst");
	}

	s->tx_done = true;

	return NULL;
}

void *async_task(void *arg)
{
	sim_t *s = (sim_t *)arg;
	bool valid;
	uhd_async_metadata_event_code_t code;

	while (!s->tx_done) {
		valid = false;

		if (uhd_tx_streamer_recv_async_msg(s->tx.streamer, &(s->async_md),
			0.1, &valid) != UHD_ERROR_NONE) {
			print_uhd_error("Failed to receive async message");
			break;
		}

		if (!valid)
			continue;

		if (uhd_async_metadata_event_code(s->async_md, &code) != UHD_ERROR_NONE)
			continue;

		switch (code) {
		case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW:
		case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW_IN_PACKET:
			s->underflow_count++;
			fputc('U', stderr);
			break;
		case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR:
		case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR_IN_BURST:
			s->seq_error_count++;
			fputc('S', stderr);
			break;
		default:
			break;
		}
	}

	return NULL;
}

int start_tx_task(sim_t *s)
{
	int status;

	status = pthread_create(&(s->tx.thread), NULL, tx_task, s);

	return(status);
}

int start_gps_task(sim_t *s)
{
	int status;

	status = pthread_create(&(s->gps.thread), NULL, gps_task, s);

	return(status);
}

int start_async_task(sim_t *s)
{
	int status;

	status = pthread_create(&(s->async_thread), NULL, async_task, s);

	return(status);
}

// Wait until gps_task is ready to feed the FIFO.
// Returns 1 when ready, 0 when the generator stopped before becoming ready
// ('q' or a signal during initialization), -1 when it failed (gps_task
// returned through its error path without setting finished).
// *gps_joined is set when the thread has already been joined here.
static int wait_for_generator(sim_t *s, bool *gps_joined)
{
	struct timespec ts;
	int ready;
	bool finished;

	while (1) {
		pthread_mutex_lock(&(s->tx.lock));
		if (!s->gps.ready && !s->finished) {
			deadline_after_ms(&ts, WAIT_TIMEOUT_MS);
			pthread_cond_timedwait(&(s->gps.initialization_done), &(s->tx.lock), &ts);
		}
		ready = s->gps.ready;
		finished = s->finished;
		pthread_mutex_unlock(&(s->tx.lock));

		if (ready)
			return 1;
		if (finished)
			return 0;

		if (pthread_tryjoin_np(s->gps.thread, NULL) == 0) {
			*gps_joined = true;
			return s->finished ? 0 : -1;
		}
	}
}

// Stop gps_task when the TX thread is not running: request the stop and
// discard FIFO contents so the generator cannot block on a full FIFO.
static void stop_generator(sim_t *s)
{
	struct timespec ts;

	stop_requested = 1;

	pthread_mutex_lock(&(s->gps.lock));
	while (!s->finished) {
		s->tail = s->head;
		pthread_cond_signal(&(s->fifo_write_ready));
		deadline_after_ms(&ts, WAIT_TIMEOUT_MS);
		pthread_cond_timedwait(&(s->fifo_read_ready), &(s->gps.lock), &ts);
	}
	pthread_mutex_unlock(&(s->gps.lock));
}

static int copy_option(char *dst, const char *src, const char *name)
{
	if (strlen(src) >= MAX_CHAR) {
		printf("ERROR: %s name is too long (max %d characters).\n", name, MAX_CHAR - 1);
		return -1;
	}
	strcpy(dst, src);
	return 0;
}

// Set *found if the TX sensor list of TX_CHANNEL contains name.
// Returns 0 on success, -1 on a UHD error.
static int has_tx_sensor(uhd_usrp_handle usrp, const char *name, bool *found)
{
	uhd_string_vector_handle names = NULL;
	size_t n, i;
	char buf[256];
	int status = -1;

	*found = false;

	if (uhd_string_vector_make(&names) != UHD_ERROR_NONE)
		return -1;

	if (uhd_usrp_get_tx_sensor_names(usrp, TX_CHANNEL, &names) != UHD_ERROR_NONE)
		goto done;

	if (uhd_string_vector_size(names, &n) != UHD_ERROR_NONE)
		goto done;

	for (i = 0; i < n; i++) {
		if (uhd_string_vector_at(names, i, buf, sizeof(buf)) != UHD_ERROR_NONE)
			goto done;
		if (strcmp(buf, name) == 0) {
			*found = true;
			break;
		}
	}
	status = 0;

done:
	uhd_string_vector_free(&names);
	return status;
}

// Wait for the TX LO to lock. Returns 0 if locked or if the device has no
// lo_locked sensor, -1 on error or timeout.
static int wait_lo_locked(uhd_usrp_handle usrp)
{
	uhd_sensor_value_handle value = NULL;
	bool found;
	bool locked = false;
	int polls;
	int max_polls = (int)(LO_LOCK_TIMEOUT_S * 100.0); // 10 ms per poll
	int status = -1;

	if (has_tx_sensor(usrp, "lo_locked", &found) != 0) {
		print_uhd_error("Failed to get TX sensor names");
		return -1;
	}

	if (!found) {
		printf("Note: no lo_locked sensor on this device; LO lock not checked.\n");
		return 0;
	}

	if (uhd_sensor_value_make(&value) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to create sensor value");
		return -1;
	}

	for (polls = 0; polls <= max_polls; polls++) {
		if (uhd_usrp_get_tx_sensor(usrp, "lo_locked", TX_CHANNEL, &value) != UHD_ERROR_NONE ||
			uhd_sensor_value_to_bool(value, &locked) != UHD_ERROR_NONE) {
			print_uhd_error("Failed to read lo_locked sensor");
			goto done;
		}
		if (locked)
			break;
		sleep_ms(10);
	}

	if (locked) {
		printf("TX LO locked.\n");
		status = 0;
	}
	else
		fprintf(stderr, "ERROR: TX LO did not lock within %.1f s.\n", LO_LOCK_TIMEOUT_S);

done:
	uhd_sensor_value_free(&value);
	return status;
}

void usage(void)
{
	printf("Usage: uhdgps [options]\n"
		"Options:\n"
		"  -e <gps_nav>     RINEX navigation file for GPS ephemerides (required)\n"
		"  -y <yuma_alm>    YUMA almanac file for GPS almanacs\n"
		"  -u <user_motion> User motion file (dynamic mode)\n"
		"  -g <nmea_gga>    NMEA GGA stream (dynamic mode)\n"
		"  -l <location>    Lat,Lon,Hgt (static mode) e.g. 35.274,137.014,100\n"
		"  -t <date,time>   Scenario start time YYYY/MM/DD,hh:mm:ss\n"
		"  -T <date,time>   Overwrite TOC and TOE to scenario start time\n"
		"  -d <duration>    Duration [sec] (max: %.0f)\n"
		"  -a <tx_gain>     TX gain [dB] above the minimum output level (default: %d)\n"
		"  -m <elv_mask>    Elevation mask [deg] (default: 0)\n"
		"  -i               Interactive mode: North='%c', South='%c', East='%c', West='%c'\n"
		"  -I               Disable ionospheric delay for spacecraft scenario\n"
		"  -N               Disable tropospheric delay\n"
		"  -p               Disable path loss and hold power level constant\n"
		"  -D <args>        UHD device args, e.g. \"serial=31XXXXX\" or \"type=b200\"\n"
		"                   (default: first device found)\n",
		((double)USER_MOTION_SIZE)/10.0,
		TX_GAIN,
		NORTH_KEY, SOUTH_KEY, EAST_KEY, WEST_KEY);

	return;
}

int main(int argc, char *argv[])
{
	sim_t s;
	const char *devargs = "";
	char strbuf[256];
	int rc = 0;

	int result;
	double duration;
	datetime_t t0;

	uhd_meta_range_handle gain_range = NULL;
	uhd_tune_request_t tune_request;
	uhd_tune_result_t tune_result;
	uhd_stream_args_t stream_args;
	size_t channel = TX_CHANNEL;
	double actual_rate;
	double actual_freq;
	double actual_bw;
	double min_gain;
	double max_gain;
	double overall_gain;
	double actual_gain;
	int tx_gain = TX_GAIN; // gain above the minimum given by -a

	bool gps_started = false;
	bool gps_joined = false;
	bool async_started = false;
	int gen_status;

	if (argc<3)
	{
		usage();
		exit(1);
	}

	// Initialize simulator (handles and buffers start out NULL)
	init_sim(&s);

	s.opt.navfile[0] = 0;
	s.opt.almfile[0] = 0;
	s.opt.umfile[0] = 0;
	s.opt.g0.week = -1;
	s.opt.g0.sec = 0.0;
	s.opt.iduration = USER_MOTION_SIZE;
	s.opt.verb = TRUE;
	s.opt.nmeaGGA = FALSE;
	s.opt.staticLocationMode = TRUE; // default user motion
	s.opt.llh[0] = 40.7850916 / R2D;
	s.opt.llh[1] = -73.968285 / R2D;
	s.opt.llh[2] = 100.0;
	s.opt.interactive = FALSE;
	s.opt.timeoverwrite = FALSE;
	s.opt.iono_enable = TRUE;
	s.opt.tropo_enable = TRUE;
	s.opt.elvmask = 0.0;
	s.opt.path_loss_enable = TRUE;

	while ((result=getopt(argc,argv,"e:y:u:g:l:T:t:d:a:m:iINpD:"))!=-1)
	{
		switch (result)
		{
		case 'e':
			if (copy_option(s.opt.navfile, optarg, "Navigation file") != 0)
				exit(1);
			break;
		case 'y':
			if (copy_option(s.opt.almfile, optarg, "Almanac file") != 0)
				exit(1);
			break;
		case 'u':
			if (copy_option(s.opt.umfile, optarg, "User motion file") != 0)
				exit(1);
			s.opt.nmeaGGA = FALSE;
			s.opt.staticLocationMode = FALSE;
			break;
		case 'g':
			if (copy_option(s.opt.umfile, optarg, "NMEA GGA file") != 0)
				exit(1);
			s.opt.nmeaGGA = TRUE;
			s.opt.staticLocationMode = FALSE;
			break;
		case 'l':
			// Static geodetic coordinates input mode
			// Added by scateu@gmail.com
			s.opt.nmeaGGA = FALSE;
			s.opt.staticLocationMode = TRUE;
			sscanf(optarg,"%lf,%lf,%lf",&s.opt.llh[0],&s.opt.llh[1],&s.opt.llh[2]);
			s.opt.llh[0] /= R2D; // convert to RAD
			s.opt.llh[1] /= R2D; // convert to RAD
			break;
		case 'T':
			s.opt.timeoverwrite = TRUE;
			if (strncmp(optarg, "now", 3)==0)
			{
				time_t timer;
				struct tm *gmt;

				time(&timer);
				gmt = gmtime(&timer);

				t0.y = gmt->tm_year+1900;
				t0.m = gmt->tm_mon+1;
				t0.d = gmt->tm_mday;
				t0.hh = gmt->tm_hour;
				t0.mm = gmt->tm_min;
				t0.sec = (double)gmt->tm_sec;

				date2gps(&t0, &s.opt.g0);

				break;
			}
			/* fall through */
		case 't':
			sscanf(optarg, "%d/%d/%d,%d:%d:%lf", &t0.y, &t0.m, &t0.d, &t0.hh, &t0.mm, &t0.sec);
			if (t0.y<=1980 || t0.m<1 || t0.m>12 || t0.d<1 || t0.d>31 ||
				t0.hh<0 || t0.hh>23 || t0.mm<0 || t0.mm>59 || t0.sec<0.0 || t0.sec>=60.0)
			{
				printf("ERROR: Invalid date and time.\n");
				exit(1);
			}
			t0.sec = floor(t0.sec);
			date2gps(&t0, &s.opt.g0);
			break;
		case 'd':
			duration = atof(optarg);
			if (duration<0.0 || duration>((double)USER_MOTION_SIZE)/10.0)
			{
				printf("ERROR: Invalid duration.\n");
				exit(1);
			}
			s.opt.iduration = (int)(duration*10.0+0.5);
			break;
		case 'a':
			tx_gain = atoi(optarg);
			if (tx_gain<0)
			{
				fprintf(stderr, "WARNING: TX gain must be zero or positive. Using 0 dB (minimum output level).\n");
				tx_gain = 0;
			}
			break;
		case 'm':
			s.opt.elvmask = atof(optarg);
			if (s.opt.elvmask<0.0 || s.opt.elvmask>90.0)
			{
				printf("ERROR: Invalid elevation mask.\n");
				exit(1);
			}
			break;
		case 'i':
			s.opt.interactive = TRUE;
			break;
		case 'I':
			s.opt.iono_enable = FALSE; // Disable ionospheric correction
			break;
		case 'N':
			s.opt.tropo_enable = FALSE; // Disable tropospheric delay
			break;
		case 'p':
			s.opt.path_loss_enable = FALSE; // Disable path loss
			break;
		case 'D':
			devargs = optarg;
			break;
		case ':':
		case '?':
			usage();
			exit(1);
		default:
			break;
		}
	}

	if (s.opt.navfile[0]==0)
	{
		printf("ERROR: GPS ephemeris file is not specified.\n");
		exit(1);
	}

	if (s.opt.umfile[0]==0 && !s.opt.staticLocationMode)
	{
		printf("ERROR: User motion file / NMEA GGA stream is not specified.\n");
		printf("You may use -l to specify the static location directly.\n");
		exit(1);
	}

	if (install_signal_handlers() != 0) {
		fprintf(stderr, "ERROR: Failed to install signal handlers.\n");
		exit(1);
	}

	// Allocate TX buffer to hold each block of samples to transmit.
	s.tx.buffer = (int16_t *)malloc(SAMPLES_PER_BUFFER * sizeof(int16_t) * 2); // for 16-bit I and Q samples

	if (s.tx.buffer == NULL) {
		fprintf(stderr, "Failed to allocate TX buffer.\n");
		rc = 1;
		goto out;
	}

	// Allocate FIFOs to hold 0.1 seconds of I/Q samples each.
	s.fifo = (int16_t *)malloc(FIFO_LENGTH * sizeof(int16_t) * 2); // for 16-bit I and Q samples

	if (s.fifo == NULL) {
		fprintf(stderr, "Failed to allocate I/Q sample buffer.\n");
		rc = 1;
		goto out;
	}

	////////////////////////////////////////////////////////////
	// Device setup
	////////////////////////////////////////////////////////////

	printf("Opening and initializing device...\n");

	// 1. Device
	if (uhd_usrp_make(&s.tx.usrp, devargs) != UHD_ERROR_NONE) {
		s.tx.usrp = NULL;
		print_uhd_error("Failed to open device");
		rc = 1;
		goto out;
	}
	if (stop_requested)
		goto interrupted;

	if (uhd_usrp_get_mboard_name(s.tx.usrp, 0, strbuf, sizeof(strbuf)) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to get board name");
		rc = 1;
		goto out;
	}
	printf("Board: %s\n", strbuf);

	// 2. Sample rate
	if (uhd_usrp_set_tx_rate(s.tx.usrp, TX_SAMPLERATE, TX_CHANNEL) != UHD_ERROR_NONE ||
		uhd_usrp_get_tx_rate(s.tx.usrp, TX_CHANNEL, &actual_rate) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set TX sample rate");
		rc = 1;
		goto out;
	}
	if (fabs(actual_rate - TX_SAMPLERATE) > 0.01) {
		fprintf(stderr, "ERROR: TX sample rate %.3f sps requested, %.3f sps actual.\n",
			(double)TX_SAMPLERATE, actual_rate);
		rc = 1;
		goto out;
	}
	printf("TX sample rate: %.3f sps\n", actual_rate);
	if (stop_requested)
		goto interrupted;

	// 3. Frequency
	memset(&tune_request, 0, sizeof(tune_request));
	tune_request.target_freq = TX_FREQUENCY;
	tune_request.rf_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO;
	tune_request.dsp_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO;
	tune_request.args = "";

	if (uhd_usrp_set_tx_freq(s.tx.usrp, &tune_request, TX_CHANNEL, &tune_result) != UHD_ERROR_NONE ||
		uhd_usrp_get_tx_freq(s.tx.usrp, TX_CHANNEL, &actual_freq) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set TX frequency");
		rc = 1;
		goto out;
	}
	if (fabs(actual_freq - TX_FREQUENCY) > TX_FREQ_TOLERANCE) {
		fprintf(stderr, "ERROR: TX frequency %.3f Hz requested, %.3f Hz actual.\n",
			TX_FREQUENCY, actual_freq);
		rc = 1;
		goto out;
	}
	printf("TX frequency: %.3f Hz\n", actual_freq);
	if (stop_requested)
		goto interrupted;

	// 4. LO lock
	if (wait_lo_locked(s.tx.usrp) != 0) {
		rc = 1;
		goto out;
	}
	if (stop_requested)
		goto interrupted;

	// 5. Bandwidth
	if (uhd_usrp_set_tx_bandwidth(s.tx.usrp, TX_BANDWIDTH, TX_CHANNEL) != UHD_ERROR_NONE ||
		uhd_usrp_get_tx_bandwidth(s.tx.usrp, TX_CHANNEL, &actual_bw) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set TX bandwidth");
		rc = 1;
		goto out;
	}
	printf("TX bandwidth: %.3f Hz\n", actual_bw);
	if (stop_requested)
		goto interrupted;

	// 6. Gain
	if (uhd_meta_range_make(&gain_range) != UHD_ERROR_NONE) {
		gain_range = NULL;
		print_uhd_error("Failed to create gain range");
		rc = 1;
		goto out;
	}
	if (uhd_usrp_get_tx_gain_range(s.tx.usrp, "", TX_CHANNEL, gain_range) != UHD_ERROR_NONE ||
		uhd_meta_range_start(gain_range, &min_gain) != UHD_ERROR_NONE ||
		uhd_meta_range_stop(gain_range, &max_gain) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to check gain range");
		rc = 1;
		goto out;
	}
	uhd_meta_range_free(&gain_range);
	gain_range = NULL;
	printf("TX gain range: [%g dB, %g dB]\n", min_gain, max_gain);

	// Overall gain relative to the minimum output level
	overall_gain = min_gain + (double)tx_gain;
	if (overall_gain > max_gain) {
		overall_gain = max_gain;
		fprintf(stderr, "WARNING: TX gain limited to %g dB on this device.\n",
			overall_gain - min_gain);
	}

	if (uhd_usrp_set_tx_gain(s.tx.usrp, overall_gain, TX_CHANNEL, "") != UHD_ERROR_NONE ||
		uhd_usrp_get_tx_gain(s.tx.usrp, TX_CHANNEL, "", &actual_gain) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set gain");
		rc = 1;
		goto out;
	}
	printf("TX gain: +%g dB above minimum (overall %g dB)\n",
		actual_gain - min_gain, actual_gain);
	if (stop_requested)
		goto interrupted;

	// 7. Antenna
	if (uhd_usrp_set_tx_antenna(s.tx.usrp, TX_ANTENNA, TX_CHANNEL) != UHD_ERROR_NONE ||
		uhd_usrp_get_tx_antenna(s.tx.usrp, TX_CHANNEL, strbuf, sizeof(strbuf)) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set TX antenna");
		rc = 1;
		goto out;
	}
	printf("TX antenna: %s\n", strbuf);
	if (stop_requested)
		goto interrupted;

	// 8. TX streamer and metadata
	memset(&stream_args, 0, sizeof(stream_args));
	stream_args.cpu_format = "sc16";
	stream_args.otw_format = "sc16";
	stream_args.args = "";
	stream_args.channel_list = &channel;
	stream_args.n_channels = 1;

	if (uhd_tx_streamer_make(&s.tx.streamer) != UHD_ERROR_NONE) {
		s.tx.streamer = NULL;
		print_uhd_error("Failed to create TX streamer");
		rc = 1;
		goto out;
	}
	if (uhd_usrp_get_tx_stream(s.tx.usrp, &stream_args, s.tx.streamer) != UHD_ERROR_NONE ||
		uhd_tx_streamer_max_num_samps(s.tx.streamer, &s.tx.max_num_samps) != UHD_ERROR_NONE) {
		print_uhd_error("Failed to set up TX stream");
		rc = 1;
		goto out;
	}
	printf("TX streamer: max %zu samples per packet\n", s.tx.max_num_samps);

	if (uhd_tx_metadata_make(&s.tx.md_sob, false, 0, 0.0, true, false) != UHD_ERROR_NONE) {
		s.tx.md_sob = NULL;
		print_uhd_error("Failed to create TX metadata");
		rc = 1;
		goto out;
	}
	if (uhd_tx_metadata_make(&s.tx.md_cont, false, 0, 0.0, false, false) != UHD_ERROR_NONE) {
		s.tx.md_cont = NULL;
		print_uhd_error("Failed to create TX metadata");
		rc = 1;
		goto out;
	}
	if (uhd_tx_metadata_make(&s.tx.md_eob, false, 0, 0.0, false, true) != UHD_ERROR_NONE) {
		s.tx.md_eob = NULL;
		print_uhd_error("Failed to create TX metadata");
		rc = 1;
		goto out;
	}
	if (uhd_async_metadata_make(&s.async_md) != UHD_ERROR_NONE) {
		s.async_md = NULL;
		print_uhd_error("Failed to create async metadata");
		rc = 1;
		goto out;
	}
	if (stop_requested)
		goto interrupted;

	////////////////////////////////////////////////////////////
	// Run
	////////////////////////////////////////////////////////////

	// Start GPS task.
	if (start_gps_task(&s) != 0) {
		fprintf(stderr, "Failed to start GPS task.\n");
		rc = 1;
		goto out;
	}
	gps_started = true;
	printf("Creating GPS task...\n");

	// Wait until GPS task is initialized
	gen_status = wait_for_generator(&s, &gps_joined);
	if (gen_status < 0) {
		fprintf(stderr, "ERROR: GPS signal generator failed.\n");
		rc = 1;
		goto join_gps;
	}
	if (gen_status == 0) {
		printf("GPS signal generator stopped before transmission started.\n");
		goto join_gps;
	}

	// Fillfull the FIFO.
	if (is_fifo_write_ready(&s))
		pthread_cond_signal(&(s.fifo_write_ready));

	// Start TX task
	if (start_tx_task(&s) != 0) {
		fprintf(stderr, "Failed to start TX task.\n");
		rc = 1;
		stop_generator(&s);
		goto join_gps;
	}
	printf("Creating TX task...\n");

	// Start async monitor task
	if (start_async_task(&s) != 0) {
		fprintf(stderr, "Failed to start async monitor task.\n");
		rc = 1;
		stop_requested = 1; // TX thread drains the FIFO and exits
	}
	else
		async_started = true;

	// Running...
	printf("Running...\n");
	printf("Press 'q' to quit.\n");

	// Wainting for TX task to complete.
	pthread_join(s.tx.thread, NULL);
	if (tx_failed)
		rc = 1;

	if (async_started) {
		pthread_join(s.async_thread, NULL);
	}

	printf("\nDone!\n");
	printf("Underflows: %lu, sequence errors: %lu\n",
		s.underflow_count, s.seq_error_count);

join_gps:
	if (gps_started && !gps_joined)
		pthread_join(s.gps.thread, NULL);
	goto out;

interrupted:
	printf("Interrupted.\n");

out:
	// Free up resources in reverse order of creation
	if (gain_range != NULL)
		uhd_meta_range_free(&gain_range);
	if (s.async_md != NULL)
		uhd_async_metadata_free(&s.async_md);
	if (s.tx.md_eob != NULL)
		uhd_tx_metadata_free(&s.tx.md_eob);
	if (s.tx.md_cont != NULL)
		uhd_tx_metadata_free(&s.tx.md_cont);
	if (s.tx.md_sob != NULL)
		uhd_tx_metadata_free(&s.tx.md_sob);
	if (s.tx.streamer != NULL)
		uhd_tx_streamer_free(&s.tx.streamer);
	if (s.tx.usrp != NULL) {
		printf("Closing device...\n");
		uhd_usrp_free(&s.tx.usrp);
	}

	if (s.fifo != NULL)
		free(s.fifo);

	if (s.tx.buffer != NULL)
		free(s.tx.buffer);

	return(rc);
}
