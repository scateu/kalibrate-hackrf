/*
 * Copyright (c) 2010, Joshua Lackey
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 
 *     *  Redistributions of source code must retain the above copyright
 *        notice, this list of conditions and the following disclaimer.
 *
 *     *  Redistributions in binary form must reproduce the above copyright
 *        notice, this list of conditions and the following disclaimer in the
 *        documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */


#include <stdio.h>
#include <stdlib.h>
#ifndef _WIN32
#include <unistd.h>
#endif
#include <string.h>
#include <pthread.h>
#include <errno.h>
#include <time.h>
#define _USE_MATH_DEFINES
#include <math.h>
#include <complex>

#include "usrp_source.h"

extern int g_verbosity;


#ifdef _WIN32
inline double
round (double x)
{
  return floor (x + 0.5);
}
#endif

usrp_source::usrp_source (float sample_rate, long int fpga_master_clock_freq)
{

  dev = 0;
  m_running = false;
  m_fpga_master_clock_freq = fpga_master_clock_freq;
  m_desired_sample_rate = sample_rate;
  m_center_freq = 0.0;
  m_freq_corr = 0;
  m_sample_rate = 0.0;
  m_decimation = 0;
  hackrf_rx_count = USB_PACKET_SIZE;
  m_cb = new circular_buffer (CB_LEN, sizeof (complex), 0);
  m_discard_next_buffer = false;

  pthread_mutex_init (&m_u_mutex, 0);
  pthread_mutex_init (&rx_mutex, 0);
  pthread_cond_init (&rx_cond, 0);
}


usrp_source::usrp_source (unsigned int decimation,
			  long int fpga_master_clock_freq)
{

  dev = 0;
  m_running = false;
  m_fpga_master_clock_freq = fpga_master_clock_freq;
  m_center_freq = 0.0;
  m_freq_corr = 0;
  m_sample_rate = 0.0;
  hackrf_rx_count = USB_PACKET_SIZE;
  m_cb = new circular_buffer (CB_LEN, sizeof (complex), 0);
  m_discard_next_buffer = false;

  pthread_mutex_init (&m_u_mutex, 0);
  pthread_mutex_init (&rx_mutex, 0);
  pthread_cond_init (&rx_cond, 0);

  m_decimation = decimation & ~1;
  if (m_decimation < 4)
    m_decimation = 4;
  if (m_decimation > 256)
    m_decimation = 256;
}


usrp_source::~usrp_source ()
{

  stop ();
  delete m_cb;
  if (dev)
    hackrf_close (dev);
  pthread_cond_destroy (&rx_cond);
  pthread_mutex_destroy (&rx_mutex);
  pthread_mutex_destroy (&m_u_mutex);
}


void
usrp_source::stop ()
{

  pthread_mutex_lock (&m_u_mutex);

  if (!m_running)
    {
      pthread_mutex_unlock (&m_u_mutex);
      return;
    }
  int result;
  result = hackrf_stop_rx (dev);
  if (result != HACKRF_SUCCESS)
    {
      printf ("hackrf_stop_rx() failed: %s (%d)\n",
	      hackrf_error_name ((hackrf_error) result), result);
      pthread_mutex_unlock (&m_u_mutex);
      exit (1);
    }
  m_running = false;
  pthread_mutex_unlock (&m_u_mutex);
}


void
usrp_source::start ()
{

  pthread_mutex_lock (&m_u_mutex);

  int result;
  result = hackrf_start_rx (dev, hackrf_rx_callback, this);
  if (result != HACKRF_SUCCESS)
    {
      printf ("hackrf_start_rx() failed: %s (%d)\n",
	      hackrf_error_name ((hackrf_error) result), result);
      pthread_mutex_unlock (&m_u_mutex);
      exit (1);
    }
  m_running = true;
  pthread_mutex_unlock (&m_u_mutex);
}


void
usrp_source::calculate_decimation ()
{

  float decimation_f;

//      decimation_f = (float)m_u_rx->fpga_master_clock_freq() / m_desired_sample_rate;
  m_decimation = (unsigned int) round (decimation_f) & ~1;

  if (m_decimation < 4)
    m_decimation = 4;
  if (m_decimation > 256)
    m_decimation = 256;
}


float
usrp_source::sample_rate ()
{

  return m_sample_rate;

}


int
usrp_source::tune (double freq)
{

  int r = 0;

  pthread_mutex_lock (&m_u_mutex);
  if (freq != m_center_freq)
    {

      double corrected_freq = freq * (1.0 + m_freq_corr / 1000000.0);
      r = hackrf_set_freq (dev, (uint64_t) round (corrected_freq));
      if (g_verbosity)
	printf ("hackrf_set_freq: %.0f\n", corrected_freq);

      if (r < 0)
	fprintf (stderr, "Tuning failed!\n");
      else
	{
	  m_center_freq = freq;
	  m_cb->flush ();
	  m_discard_next_buffer = true;
	}
    }

  pthread_mutex_unlock (&m_u_mutex);

  return (r == HACKRF_SUCCESS) ? 1 : 0;
}

int
usrp_source::set_freq_correction (int ppm)
{
  pthread_mutex_lock (&m_u_mutex);
  int r = HACKRF_SUCCESS;
  if (m_center_freq > 0.0)
    {
      double corrected_freq = m_center_freq * (1.0 + ppm / 1000000.0);
      r = hackrf_set_freq (dev, (uint64_t) round (corrected_freq));
    }
  if (r == HACKRF_SUCCESS)
    {
      m_freq_corr = ppm;
      if (m_center_freq > 0.0)
	{
	  m_cb->flush ();
	  m_discard_next_buffer = true;
	}
    }
  else
    fprintf (stderr, "Failed to apply frequency correction: %s (%d)\n",
	     hackrf_error_name ((hackrf_error) r), r);
  pthread_mutex_unlock (&m_u_mutex);
  return r;
}

bool
usrp_source::set_antenna (int antenna)
{

  return 0;
}

bool
usrp_source::set_gain (int amp_gain, int lna_gain, int vga_gain)
{
  if ((amp_gain != 0 && amp_gain != 1) || lna_gain < 0 || vga_gain < 0)
    {
      fprintf (stderr, "Invalid HackRF gain.\n");
      return false;
    }

  if (lna_gain > 40)
    lna_gain = 40;
  if (vga_gain > 62)
    vga_gain = 62;
  lna_gain = (((lna_gain + 7) / 8) * 8);
  vga_gain = (((vga_gain + 1) / 2) * 2);
  if (g_verbosity)
    printf ("hackrf: set gain %d/%d/%d\n", amp_gain, vga_gain, lna_gain);

  int r = hackrf_set_amp_enable (dev, amp_gain);
  if (r == HACKRF_SUCCESS)
    r = hackrf_set_vga_gain (dev, vga_gain);
  if (r == HACKRF_SUCCESS)
    r = hackrf_set_lna_gain (dev, lna_gain);
  if (r != HACKRF_SUCCESS)
    fprintf (stderr, "Failed to set HackRF gain: %s (%d)\n",
	     hackrf_error_name ((hackrf_error) r), r);
  return r == HACKRF_SUCCESS;
}


/*
 * open() should be called before multiple threads access usrp_source.
 */
int
usrp_source::open (unsigned int subdev)
{
  int r;
  uint32_t samp_rate;

  samp_rate = m_fpga_master_clock_freq; // from constructor
  if (g_verbosity)
    printf ("hackrf_init()\n");
  r = hackrf_init ();
  if (r != HACKRF_SUCCESS)
    {
      printf ("hackrf_init() failed.");
      return -1;
    }

  if (g_verbosity)
    printf ("hackrf_open()\n");
  hackrf_device_list_t *devices = hackrf_device_list ();
  if (!devices)
    {
      fprintf (stderr, "Failed to list HackRF devices.\n");
      return -1;
    }
  if (subdev >= (unsigned int) devices->devicecount)
    {
      fprintf (stderr, "HackRF device index %u not found (%d devices).\n",
	       subdev, devices->devicecount);
      hackrf_device_list_free (devices);
      return -1;
    }
  r = hackrf_device_list_open (devices, subdev, &dev);
  hackrf_device_list_free (devices);
  if (r != HACKRF_SUCCESS)
    {
      fprintf (stderr, "Failed to open HackRF device %u: %s (%d)\n",
	       subdev, hackrf_error_name ((hackrf_error) r), r);
      return -1;
    }

  /* Set the sample rate */
  r = hackrf_set_sample_rate (dev, samp_rate);
  if (g_verbosity)
    printf ("hackrf_set_sample_rate(%u)\n", samp_rate);
  if (r != HACKRF_SUCCESS)
    {
      fprintf (stderr, "Failed to set sample rate: %s (%d)\n",
	       hackrf_error_name ((hackrf_error) r), r);
      return -1;
    }
  m_sample_rate = samp_rate;

  r = hackrf_set_baseband_filter_bandwidth (dev, 1750000);
  if (r != HACKRF_SUCCESS)
    {
      printf ("hackrf_baseband_filter_bandwidth_set() failed: \n");
      return -1;
    }
  return 0;
}

#define FLUSH_SIZE		512

int
hackrf_rx_callback (hackrf_transfer * transfer)
{
  //printf("hackrf_rx_callback()\n");
  usrp_source *u;
  u = (usrp_source *) (transfer->rx_ctx);

  if (transfer->valid_length <= 0)
    return 0;
  pthread_mutex_lock (&u->rx_mutex);
  size_t available = usrp_source::USB_PACKET_SIZE - u->hackrf_rx_count;
  size_t bytes_to_write = transfer->valid_length;
  if (bytes_to_write > available)
    bytes_to_write = available;
  if (bytes_to_write)
    {
      memcpy (u->ubuf + u->hackrf_rx_count, transfer->buffer, bytes_to_write);
      u->hackrf_rx_count += bytes_to_write;
      if (u->hackrf_rx_count == usrp_source::USB_PACKET_SIZE)
	pthread_cond_signal (&u->rx_cond);
    }
  pthread_mutex_unlock (&u->rx_mutex);
  return (0);
}


int
usrp_source::fill (unsigned int num_samples, unsigned int *overrun_i)
{

  unsigned int i, j, space;
  complex *c;
  if (num_samples > USB_PACKET_SIZE / 2)
    {
      fprintf (stderr, "Requested sample window exceeds receive buffer.\n");
      return -1;
    }
  if (m_cb->data_available () > 0 && m_cb->data_available () < num_samples)
    {
      fprintf (stderr, "Cannot join non-contiguous HackRF sample windows.\n");
      return -1;
    }
  if (overrun_i)
    *overrun_i = 0;

  while ((m_cb->data_available () < num_samples)
	 && (m_cb->space_available () > 0))
    {
      pthread_mutex_lock (&rx_mutex);
      hackrf_rx_count = 0;
      struct timespec deadline;
      if (clock_gettime (CLOCK_REALTIME, &deadline) != 0)
	{
	  perror ("clock_gettime");
	  pthread_mutex_unlock (&rx_mutex);
	  return -1;
	}
      deadline.tv_sec += 5;
      while (hackrf_rx_count < USB_PACKET_SIZE)
	{
	  int result = pthread_cond_timedwait (&rx_cond, &rx_mutex, &deadline);
	  if (result != 0)
	    {
	      fprintf (stderr, "Failed to receive HackRF samples: %s\n",
		       strerror (result));
	      pthread_mutex_unlock (&rx_mutex);
	      return -1;
	    }
	}
      if (m_discard_next_buffer)
	{
	  // The first transfer after tuning may contain samples from the old frequency.
	  m_discard_next_buffer = false;
	  pthread_mutex_unlock (&rx_mutex);
	  continue;
	}
      c = (complex *) m_cb->poke (&space);
      if (space > USB_PACKET_SIZE / 2)
	space = USB_PACKET_SIZE / 2;
      for (i = 0, j = 0; i < space; i += 1, j += 2)
	c[i] = complex (ubuf[j] * 256, ubuf[j + 1] * 256);
      m_cb->wrote (i);
      pthread_mutex_unlock (&rx_mutex);
    }
  return 0;
}



/*
 * Don't hold a lock on this and use the usrp at the same time.
 */
circular_buffer *
usrp_source::get_buffer ()
{

  return m_cb;
}


int
usrp_source::flush (unsigned int flush_count)
{

  m_cb->flush ();
  //fill(flush_count * FLUSH_SIZE, 0);
  m_cb->flush ();

  return 0;
}
