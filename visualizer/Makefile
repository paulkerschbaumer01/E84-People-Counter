PYTHON ?= python
SCRIPT ?= position_heatmap.py
BAUD ?= 460800
OUT ?= recordings
DT ?= 0.2
SPEED ?= 1.0

.PHONY: help record-and-png record-only replay replay-fast replay-fixed replay-loop

help:
	@echo "Targets:"
	@echo "  make record-and-png		[PORT=...] [BAUD=...] [OUT=...]"
	@echo "  make record-only  		[PORT=...] [BAUD=...] [OUT=...]"
	@echo "  make replay         		CSV=path/to/heatmaps.csv [SPEED=...]"
	@echo "  make replay-fast    		CSV=path/to/heatmaps.csv [SPEED=2.0]"
	@echo "  make replay-fixed   		CSV=path/to/heatmaps.csv [DT=0.1]"
	@echo "  make replay-loop    		CSV=path/to/heatmaps.csv [SPEED=...]"

record-and-png:
	$(PYTHON) $(SCRIPT) --baud $(BAUD) --output-dir "$(OUT)" $(if $(PORT),--port "$(PORT)",)

record-only:
	$(PYTHON) $(SCRIPT) --baud $(BAUD) --output-dir "$(OUT)" --no-png $(if $(PORT),--port "$(PORT)",)

replay:
	$(PYTHON) $(SCRIPT) --replay "$(CSV)" --speed $(SPEED) --dt $(DT)

replay-fast:
	$(PYTHON) $(SCRIPT) --replay "$(CSV)" --speed $(or $(SPEED),2.0) --dt $(DT)

replay-fixed:
	$(PYTHON) $(SCRIPT) --replay "$(CSV)" --fixed-dt --dt $(DT)

replay-loop:
	@test -n "$(CSV)" || { echo "Usage: make replay-loop CSV=recordings/run_.../heatmaps.csv"; exit 1; }
	$(PYTHON) $(SCRIPT) --replay "$(CSV)" --speed $(SPEED) --dt $(DT) --loop
