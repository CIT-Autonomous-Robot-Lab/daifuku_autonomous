LUALATEX ?= lualatex

.PHONY: all clean
all: checklist.pdf

checklist.pdf: checklist.tex Makefile
	$(LUALATEX) -interaction=nonstopmode -halt-on-error -file-line-error checklist.tex

clean:
	rm -f checklist.aux checklist.log checklist.pdf
