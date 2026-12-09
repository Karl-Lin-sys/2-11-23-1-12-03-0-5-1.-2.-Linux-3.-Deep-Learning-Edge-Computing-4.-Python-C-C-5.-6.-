CXX ?= g++
CXXFLAGS ?= -O3 -std=c++17 -fPIC -Wall -Wextra

all: libpid.so

libpid.so: pid.cpp
	$(CXX) $(CXXFLAGS) -shared -o $@ $<

clean:
	rm -f libpid.so
