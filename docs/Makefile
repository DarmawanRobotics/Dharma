# Dharma documentation: draw.io diagrams, the technical manual and the paper.
#
#   make            diagrams (when draw.io is installed), then the manual and the paper
#   make diagrams   export diagrams/*.drawio to diagrams/pdf (cropped) and diagrams/svg
#   make manual     build/manual/dharma_manual.pdf
#   make paper      build/paper/dharma.pdf
#   make pdf        manual and paper, copied to pdf/ (the committed PDFs)
#   make reference  regenerate manual/generated from the packages under SRC (default ../src)
#   make check      what CI checks: generated tables match the code, no export older than its source
#   make clean      remove build/ (the exported diagrams are kept: they are committed)
#
# The exported diagrams and pdf/ are committed, so LaTeX builds without draw.io. Without draw.io on PATH the
# diagram step is skipped with a note. Headless export needs xvfb-run; DRAWIO_DOCKER=1 exports with the
# draw.io image below instead (Docker only, no draw.io installation).

DRAWIO ?= drawio
XVFB ?= xvfb-run -a
DRAWIO_FLAGS ?= --no-sandbox
DRAWIO_IMAGE ?= rlespinasse/drawio-desktop-headless:v1.79.0
ifeq ($(DRAWIO_DOCKER),1)
DRAWIO := docker run --rm -u $(shell id -u):$(shell id -g) -e HOME=/tmp -v "$(CURDIR)":/data -w /data $(DRAWIO_IMAGE)
XVFB :=
DRAWIO_FLAGS :=
endif
LATEXMK ?= latexmk
LATEXFLAGS ?= -pdf -interaction=nonstopmode -halt-on-error -file-line-error

SOURCES := $(wildcard diagrams/*.drawio)
NAMES := $(notdir $(basename $(SOURCES)))
PDFS := $(addprefix diagrams/pdf/,$(addsuffix .pdf,$(NAMES)))
SVGS := $(addprefix diagrams/svg/,$(addsuffix .svg,$(NAMES)))
HAVE_DRAWIO := $(shell command -v $(firstword $(DRAWIO)) 2>/dev/null)

COMMON := authors.tex macros.tex
MANUAL_TEX := manual/dharma_manual.tex $(wildcard manual/chapters/*.tex manual/generated/*.tex)
PAPER_TEX := paper/dharma.tex $(wildcard paper/sections/*.tex) paper/references.bib

.PHONY: all diagrams manual paper pdf reference check clean

all: diagrams manual paper

ifneq ($(HAVE_DRAWIO),)
diagrams: $(PDFS) $(SVGS)

diagrams/pdf/%.pdf: diagrams/%.drawio
	@mkdir -p $(@D)
	$(XVFB) $(DRAWIO) $(DRAWIO_FLAGS) -x -f pdf --crop -o $@ $< 2>/dev/null

diagrams/svg/%.svg: diagrams/%.drawio
	@mkdir -p $(@D)
	$(XVFB) $(DRAWIO) $(DRAWIO_FLAGS) -x -f svg --svg-theme light -o $@ $< 2>/dev/null
	@# drop the PNG fallbacks of the HTML labels (browsers render the labels themselves)
	sed -E 's#<image [^>]*xlink:href="data:image/png;base64,[^"]*"/>##g' $@ > $@.tmp && mv $@.tmp $@
else
diagrams:
	@echo "$(DRAWIO) not found: using the committed diagrams/pdf and diagrams/svg"
endif

manual: build/manual/dharma_manual.pdf

paper: build/paper/dharma.pdf

build/manual/dharma_manual.pdf: $(MANUAL_TEX) $(COMMON) $(PDFS)
	cd manual && BIBINPUTS=../paper: $(LATEXMK) $(LATEXFLAGS) -outdir=../build/manual dharma_manual.tex

build/paper/dharma.pdf: $(PAPER_TEX) $(COMMON) $(PDFS)
	cd paper && $(LATEXMK) $(LATEXFLAGS) -outdir=../build/paper dharma.tex

# the PDFs committed in pdf/, readable on GitHub without a LaTeX installation
pdf: manual paper
	@mkdir -p pdf
	cp build/manual/dharma_manual.pdf pdf/dharma_manual.pdf
	cp build/paper/dharma.pdf pdf/dharma_paper.pdf

SRC ?= ../src
reference:
	python3 manual/tools/reference.py --src $(SRC)

check:
	python3 manual/tools/reference.py --src $(SRC) --check
	python3 ../scripts/docs_fresh.py

clean:
	rm -rf build
