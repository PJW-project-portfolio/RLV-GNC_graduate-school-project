#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p ../../outputs/aero_paper
build=../../outputs/aero_paper
compile() {
    pdflatex -interaction=nonstopmode -halt-on-error -output-directory="$build" report_aero.tex > "$build/build.log"
}
compile
BIBINPUTS="$PWD:"; export BIBINPUTS; (cd "$build" && bibtex report_aero)
compile
compile
if grep -Eq 'Overfull|undefined references|Citation .* undefined' "$build/report_aero.log"; then
    echo "Check layout or references in $build/report_aero.log"
    exit 1
fi
cp "$build/report_aero.pdf" report_aero.pdf
