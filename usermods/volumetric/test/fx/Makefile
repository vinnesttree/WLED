# Host tests for the volumetric effects (usermods/volumetric/fx). `make` runs everything.
PY ?= /home/user/.venv-tl/bin/python
TREELIGHTS ?= /home/user/TreeLights/server
OUT ?= build
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wdouble-promotion -Wfloat-conversion -fno-exceptions -fno-rtti
FX := ../../fx
FX_SRC := $(FX)/vol_fx.cpp $(FX)/vol_fx_3d.cpp $(FX)/vol_fx_more.cpp
FX_HDR := $(FX)/vol_fx.h $(FX)/vol_fx_base.h

.PHONY: all test clean
all: test

$(OUT)/fx_test: fx_test.cpp $(FX_SRC) $(FX_HDR)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) -o $@ fx_test.cpp $(FX_SRC)

$(OUT)/ref.bin: make_ref.py
	@mkdir -p $(OUT)
	TREELIGHTS=$(TREELIGHTS) $(PY) make_ref.py $(OUT)

test: $(OUT)/fx_test $(OUT)/ref.bin
	$(OUT)/fx_test $(OUT)/ref.bin

clean:
	rm -rf $(OUT)
