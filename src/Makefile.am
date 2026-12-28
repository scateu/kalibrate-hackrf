bin_PROGRAMS = kal
check_PROGRAMS = test_rx
TESTS = $(check_PROGRAMS)

kal_SOURCES = \
   arfcn_freq.cc \
   c0_detect.cc	 \
   circular_buffer.cc \
   fcch_detector.cc \
   kal.cc \
   offset.cc \
   usrp_source.cc \
   util.cc\
   arfcn_freq.h \
   c0_detect.h \
   circular_buffer.h \
   fcch_detector.h \
   offset.h \
   usrp_complex.h \
   usrp_source.h \
   util.h\
   version.h

kal_CXXFLAGS = $(FFTW3_CFLAGS) $(LIBHACKRF_CFLAGS)

test_rx_SOURCES = test_rx.cc usrp_source.cc circular_buffer.cc \
   fcch_detector.cc offset.cc util.cc
test_rx_CXXFLAGS = $(FFTW3_CFLAGS) $(LIBHACKRF_CFLAGS) -pthread
test_rx_LDFLAGS = -pthread

if DARWIN
kal_LDADD = $(FFTW3_LIBS) $(LIBHACKRF_LIBS)
test_rx_LDADD = $(FFTW3_LIBS)
else
kal_LDADD = $(FFTW3_LIBS) $(LIBHACKRF_LIBS) -lrt
test_rx_LDADD = $(FFTW3_LIBS) -lrt
endif
