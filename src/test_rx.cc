#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <string>
#include <vector>
#include <unistd.h>

#include "usrp_source.h"
#include "fcch_detector.h"
#include "offset.h"

int g_verbosity = 0;
int g_debug = 0;

static double configured_rate;
static uint32_t configured_bandwidth;
static uint64_t configured_frequency;
static int sample_rate_result = HACKRF_SUCCESS;
static int frequency_result = HACKRF_SUCCESS;
static int selected_device = -1;
static int configured_amp = -1, configured_lna = -1, configured_vga = -1;
static int gain_result = HACKRF_SUCCESS;

extern "C" {
int hackrf_init () { return HACKRF_SUCCESS; }
hackrf_device_list_t *hackrf_device_list ()
{
  static hackrf_device_list_t list = {};
  list.devicecount = 2;
  return &list;
}
void hackrf_device_list_free (hackrf_device_list_t *) {}
int hackrf_device_list_open (hackrf_device_list_t *, int index, hackrf_device **dev)
{
  selected_device = index;
  *dev = reinterpret_cast<hackrf_device *> (1);
  return HACKRF_SUCCESS;
}
int hackrf_close (hackrf_device *) { return HACKRF_SUCCESS; }
int hackrf_start_rx (hackrf_device *, hackrf_sample_block_cb_fn, void *)
{
  return HACKRF_SUCCESS;
}
int hackrf_stop_rx (hackrf_device *) { return HACKRF_SUCCESS; }
int hackrf_set_sample_rate (hackrf_device *, double rate)
{
  configured_rate = rate;
  return sample_rate_result;
}
int hackrf_set_baseband_filter_bandwidth (hackrf_device *, uint32_t bandwidth)
{
  configured_bandwidth = bandwidth;
  return HACKRF_SUCCESS;
}
int hackrf_set_freq (hackrf_device *, uint64_t frequency)
{
  configured_frequency = frequency;
  return frequency_result;
}
int hackrf_set_amp_enable (hackrf_device *, uint8_t gain)
{ configured_amp = gain; return gain_result; }
int hackrf_set_lna_gain (hackrf_device *, uint32_t gain)
{ configured_lna = gain; return gain_result; }
int hackrf_set_vga_gain (hackrf_device *, uint32_t gain)
{ configured_vga = gain; return gain_result; }
const char *hackrf_error_name (enum hackrf_error) { return "test error"; }
}

struct producer_args
{
  usrp_source *source;
  std::vector<uint8_t> *samples;
  unsigned int chunk_size;
};

static void *
produce_samples (void *arg)
{
  producer_args *p = static_cast<producer_args *> (arg);
  for (unsigned int offset = 0; offset < p->samples->size ();)
    {
      bool ready = false;
      for (int i = 0; i < 5000 && !ready; ++i)
	{
	  pthread_mutex_lock (&p->source->rx_mutex);
	  ready = p->source->hackrf_rx_count == 0;
	  pthread_mutex_unlock (&p->source->rx_mutex);
	  if (!ready)
	    usleep (1000);
	}
      if (!ready)
	return 0;

      unsigned int end = offset + usrp_source::USB_PACKET_SIZE;
      if (end > p->samples->size ())
	end = p->samples->size ();
      while (offset < end)
	{
	  unsigned int n = end - offset;
	  if (n > p->chunk_size)
	    n = p->chunk_size;
	  hackrf_transfer transfer = {};
	  transfer.rx_ctx = p->source;
	  transfer.buffer = &(*p->samples)[offset];
	  transfer.valid_length = n;
	  hackrf_rx_callback (&transfer);
	  offset += n;
	}
    }
  return 0;
}

static bool
test_device_and_gains ()
{
  usrp_source source (7u, 2000000);
  if (source.open (1) != 0 || selected_device != 1)
    return false;
  if (!source.set_gain (1, 16, 24) ||
      !source.set_gain (0, 0, 0) ||
      configured_amp != 0 || configured_lna != 0 || configured_vga != 0)
    return false;
  if (source.set_gain (0, -1, 0) || source.set_gain (0, 0, -1))
    return false;
  gain_result = HACKRF_ERROR_INVALID_PARAM;
  bool rejected = !source.set_gain (0, 0, 0);
  gain_result = HACKRF_SUCCESS;
  usrp_source missing (7u, 2000000);
  selected_device = -1;
  return rejected && missing.open (2) == -1 && selected_device == -1;
}

static bool
test_capture (unsigned int chunk_size)
{
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0 || source.sample_rate () != 2000000 ||
      configured_rate != 2000000 || configured_bandwidth != 1750000)
    return false;

  std::vector<uint8_t> samples (usrp_source::USB_PACKET_SIZE);
  for (unsigned int i = 0; i < samples.size (); ++i)
    samples[i] = (i + i / 256) % 256;
  producer_args args = { &source, &samples, chunk_size };
  pthread_t producer;
  if (pthread_create (&producer, 0, produce_samples, &args) != 0)
    return false;

  unsigned int overruns = 99;
  int result = source.fill (samples.size () / 2, &overruns);
  pthread_join (producer, 0);
  if (result != 0 || overruns != 0)
    return false;

  unsigned int count;
  complex *actual = static_cast<complex *> (source.get_buffer ()->peek (&count));
  if (count != samples.size () / 2)
    return false;
  for (unsigned int i = 0; i < count; ++i)
    {
      if (actual[i].real () != static_cast<int8_t> (samples[2 * i]) * 256 ||
	  actual[i].imag () != static_cast<int8_t> (samples[2 * i + 1]) * 256)
	return false;
    }
  return true;
}

static bool
test_frequency_correction ()
{
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0 || source.m_freq_corr != 0 ||
      source.set_freq_correction (20) != 0 || !source.tune (900000000) ||
      configured_frequency != 900018000)
    return false;
  if (source.set_freq_correction (-10) != 0 ||
      configured_frequency != 899991000 || source.m_freq_corr != -10)
    return false;
  frequency_result = HACKRF_ERROR_INVALID_PARAM;
  bool rejected = source.set_freq_correction (5) != 0 &&
    source.m_freq_corr == -10 && !source.tune (901000000);
  frequency_result = HACKRF_SUCCESS;
  return rejected &&
    fabs (clock_error_ppm (0, -4500, 0, 900000000) - 5) < 0.0001 &&
    fabs (clock_error_ppm (20, -22500, 0, 900000000) - 5) < 0.0001 &&
    fabs (clock_error_ppm (-10, 4500, 0, 900000000) - 5) < 0.0001 &&
    fabs (clock_error_ppm (0, -5500, 1000, 900000000) - 5) < 0.0001;
}

static bool
test_noncontiguous_capture_rejected ()
{
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0 ||
      source.fill (usrp_source::USB_PACKET_SIZE / 2 + 1, 0) != -1)
    return false;
  complex previous (1, 2);
  source.get_buffer ()->write (&previous, 1);
  return source.fill (2, 0) == -1;
}

static bool
test_retune_discards_old_samples ()
{
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0 || !source.tune (900000000))
    return false;
  std::vector<uint8_t> samples (2 * usrp_source::USB_PACKET_SIZE, 1);
  for (unsigned int i = usrp_source::USB_PACKET_SIZE; i < samples.size (); ++i)
    samples[i] = 2;
  producer_args args = { &source, &samples, 32768 };
  pthread_t producer;
  if (pthread_create (&producer, 0, produce_samples, &args) != 0)
    return false;
  int result = source.fill (usrp_source::USB_PACKET_SIZE / 2, 0);
  pthread_join (producer, 0);
  unsigned int count;
  complex *actual = static_cast<complex *> (source.get_buffer ()->peek (&count));
  return result == 0 && count == usrp_source::USB_PACKET_SIZE / 2 &&
    actual[0] == complex (512, 512) &&
    actual[count - 1] == complex (512, 512);
}

static bool
test_fcch_frequency ()
{
  const double sample_rate = 500000.0;
  const double frequency = 1625000.0 / 24.0 + 3000.0;
  std::vector<complex> samples (1024);
  for (unsigned int i = 0; i < samples.size (); ++i)
    {
      double phase = 2.0 * 3.14159265358979323846 * frequency * i / sample_rate;
      samples[i] = complex (cos (phase), sin (phase));
    }
  fcch_detector detector (sample_rate * 4);
  float peak_to_mean;
  double measured = detector.freq_detect (&samples[0], samples.size (),
					  &peak_to_mean);
  return fabs (measured - frequency) < 500.0 && peak_to_mean > 50;
}

static double
filter_gain (fcch_detector &detector, double frequency)
{
  const double sample_rate = 2000000.0;
  std::vector<complex> input (32768);
  for (unsigned int i = 0; i < input.size (); ++i)
    {
      double phase = 2.0 * 3.14159265358979323846 * frequency * i / sample_rate;
      input[i] = complex (cos (phase), sin (phase));
    }
  std::vector<complex> output;
  detector.filter_channel (&input[0], input.size (), output);
  double magnitude = 0;
  for (unsigned int i = 0; i < output.size (); ++i)
    magnitude += abs (output[i]);
  return output.empty () ? 0 : magnitude / output.size ();
}

static bool
test_channel_filter ()
{
  fcch_detector detector (2000000);
  double pass_positive = filter_gain (detector, 107708.333);
  double pass_negative = filter_gain (detector, -107708.333);
  double stop_positive = filter_gain (detector, 200000);
  double stop_negative = filter_gain (detector, -200000);
  if (pass_positive < 0.95 || pass_negative < 0.95 ||
      stop_positive > 0.01 || stop_negative > 0.01)
    {
      fprintf (stderr, "Channel filter gains: %.5f %.5f %.5f %.5f\n",
	       pass_positive, pass_negative, stop_positive, stop_negative);
      return false;
    }
  return true;
}

static bool
test_short_and_silent_input ()
{
  fcch_detector detector (2000000);
  std::vector<complex> samples (4096, complex (0, 0));
  std::vector<complex> filtered (1, complex (1, 1));
  detector.filter_channel (&samples[0], 128, filtered);
  if (!filtered.empty ())
    return false;
  unsigned int consumed = 99;
  if (detector.scan (&samples[0], 128, 0, &consumed) || consumed != 128)
    return false;
  consumed = 99;
  return !detector.scan (&samples[0], samples.size (), 0, &consumed) &&
    consumed == samples.size ();
}

static bool
test_missing_home ()
{
  const char *home = getenv ("HOME");
  const bool had_home = home != 0;
  const std::string saved_home = home ? home : "";
  if (unsetenv ("HOME") != 0)
    return false;
  bool result = test_fcch_frequency ();
  if (had_home && setenv ("HOME", saved_home.c_str (), 1) != 0)
    return false;
  return result;
}

struct silent_producer_args
{
  usrp_source *source;
  std::atomic<bool> *stop;
};

static void *
produce_silence (void *arg)
{
  silent_producer_args *p = static_cast<silent_producer_args *> (arg);
  std::vector<uint8_t> samples (usrp_source::USB_PACKET_SIZE, 0);
  while (!p->stop->load ())
    {
      pthread_mutex_lock (&p->source->rx_mutex);
      bool ready = p->source->hackrf_rx_count == 0;
      pthread_mutex_unlock (&p->source->rx_mutex);
      if (ready)
	{
	  hackrf_transfer transfer = {};
	  transfer.rx_ctx = p->source;
	  transfer.buffer = &samples[0];
	  transfer.valid_length = samples.size ();
	  hackrf_rx_callback (&transfer);
	}
      else
	usleep (1000);
    }
  return 0;
}

static bool
test_missing_signal_timeout ()
{
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0)
    return false;
  std::atomic<bool> stop (false);
  silent_producer_args args = { &source, &stop };
  pthread_t producer;
  if (pthread_create (&producer, 0, produce_silence, &args) != 0)
    return false;
  int result = offset_detect (&source, 0, 1);
  stop.store (true);
  pthread_join (producer, 0);
  return result == -1;
}

static bool
test_fcch_burst (double offset, bool earlier_tone = false)
{
  const double sample_rate = 2000000.0;
  const double frequency = 1625000.0 / 24.0 + offset;
  std::vector<uint8_t> samples (usrp_source::USB_PACKET_SIZE);
  uint32_t noise = 1;
  for (unsigned int i = 0; i < samples.size () / 2; ++i)
    {
      noise = noise * 1664525u + 1013904223u;
      float real = static_cast<int> ((noise >> 16) % 7) - 3;
      noise = noise * 1664525u + 1013904223u;
      float imag = static_cast<int> ((noise >> 16) % 7) - 3;
      if (earlier_tone && i >= 20000 && i < 21080)
	{
	  double phase = 2.0 * 3.14159265358979323846 * 130000.0 * i / sample_rate;
	  real += 90 * cos (phase);
	  imag += 90 * sin (phase);
	}
      if (i >= 50000 && i < 51080)
	{
	  double phase = 2.0 * 3.14159265358979323846 * frequency * i / sample_rate;
	  real += 90 * cos (phase);
	  imag += 90 * sin (phase);
	}
      samples[2 * i] = static_cast<int8_t> (real);
      samples[2 * i + 1] = static_cast<int8_t> (imag);
    }
  usrp_source source (7u, 2000000);
  if (source.open (0) != 0)
    return false;
  producer_args args = { &source, &samples, 8192 };
  pthread_t producer;
  if (pthread_create (&producer, 0, produce_samples, &args) != 0)
    return false;
  int result = source.fill (samples.size () / 2, 0);
  pthread_join (producer, 0);
  if (result != 0)
    return false;
  unsigned int count;
  complex *actual = static_cast<complex *> (source.get_buffer ()->peek (&count));
  fcch_detector detector (source.sample_rate ());
  float measured = 0;
  unsigned int consumed = 0;
  bool found = detector.scan (actual, count, &measured, &consumed);
  if (!found || fabs (measured - frequency) >= 500.0)
    fprintf (stderr, "FCCH offset %.0f: found=%d measured=%.1f expected=%.1f\n",
	     offset, found, measured, frequency);
  return found &&
    count == samples.size () / 2 && consumed == count &&
    fabs (measured - frequency) < 500.0;
}

int
main ()
{
  if (!test_device_and_gains ())
    {
      fprintf (stderr, "HackRF device selection or gain test failed\n");
      return 1;
    }
  if (!test_capture (8192) || !test_capture (usrp_source::USB_PACKET_SIZE))
    {
      fprintf (stderr, "HackRF sample capture test failed\n");
      return 1;
    }
  if (!test_frequency_correction ())
    {
      fprintf (stderr, "HackRF frequency correction test failed\n");
      return 1;
    }
  if (!test_noncontiguous_capture_rejected ())
    {
      fprintf (stderr, "Non-contiguous capture test failed\n");
      return 1;
    }
  if (!test_retune_discards_old_samples ())
    {
      fprintf (stderr, "Retune sample discard test failed\n");
      return 1;
    }
  if (!test_fcch_frequency () || !test_missing_home ())
    {
      fprintf (stderr, "FCCH frequency measurement test failed\n");
      return 1;
    }
  if (!test_channel_filter () || !test_short_and_silent_input ())
    {
      fprintf (stderr, "GSM channel filter test failed\n");
      return 1;
    }
  if (!test_missing_signal_timeout ())
    {
      fprintf (stderr, "Missing FCCH signal timeout test failed\n");
      return 1;
    }
  if (!test_fcch_burst (0) || !test_fcch_burst (3000) ||
      !test_fcch_burst (36500) || !test_fcch_burst (-39000) ||
      !test_fcch_burst (39000) || !test_fcch_burst (0, true))
    {
      fprintf (stderr, "FCCH burst detection test failed\n");
      return 1;
    }
  sample_rate_result = HACKRF_ERROR_INVALID_PARAM;
  usrp_source source (7u, 2000000);
  if (source.open (0) != -1)
    {
      fprintf (stderr, "HackRF sample rate failure test failed\n");
      return 1;
    }
  return 0;
}
