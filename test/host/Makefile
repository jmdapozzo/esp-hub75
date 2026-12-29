# Host tests of the GDMA backend's drawing (bitplane_test.cpp) and the FM6373 frame format (fm6373_test.cpp).
# make check: build and run them.
LIB := ../../components/hub75
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -isystem stubs -isystem $(LIB)/include -isystem $(LIB)/src

bitplane_test: bitplane_test.cpp reference_draw.h target.h $(LIB)/src/platforms/gdma/gdma_frame_writer.h
	$(CXX) $(CXXFLAGS) -o $@ bitplane_test.cpp

FM6373_DEPS := fm6373_test.cpp $(LIB)/src/platforms/gdma/fm6373_frame.h

fm6373_test: $(FM6373_DEPS)
	$(CXX) $(CXXFLAGS) -o $@ fm6373_test.cpp

# The wider row pulse and earlier row address offered in menuconfig
fm6373_test_wide: $(FM6373_DEPS)
	$(CXX) $(CXXFLAGS) -DHUB75_FM6373_OE_CLOCKS=4 -DHUB75_FM6373_ROW_LEAD_CLOCKS=16 -o $@ fm6373_test.cpp

check: bitplane_test fm6373_test fm6373_test_wide
	./bitplane_test
	./fm6373_test
	./fm6373_test_wide

clean:
	rm -f bitplane_test fm6373_test fm6373_test_wide

.PHONY: check clean
