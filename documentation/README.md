# SDF Technical Report Generation

The verification report layout is based on the approved VER-ROT-002 report.
Markdown is the authoritative document source. The generated PDF is a reviewable
publication artifact, not new verification evidence. No simulation build or
Python third-party packages are required.

## Dependencies

- Python 3 (standard library only)
- Pandoc (reference build: 3.1.11.1)
- XeLaTeX / TeX Live, including STIX Two Math and the packages imported by the template
- Liberation Serif, Lato and DejaVu Sans Mono for the original SDF typography
  (Latin Modern substitutes are available for the three text families).

Ubuntu (a broad TeX installation to avoid missing package/font issues):

```bash
sudo apt update
sudo apt install python3 pandoc texlive-xetex texlive-latex-extra \
  texlive-fonts-recommended texlive-fonts-extra fonts-liberation \
  fonts-lato fonts-dejavu-core
```

macOS with Homebrew:

```bash
brew install pandoc python
brew install --cask mactex-no-gui
export PATH="/Library/TeX/texbin:$PATH"
```

Install the three preferred text fonts using Font Book if they are absent.
The script does not download fonts or packages. Confirm `pandoc --version`,
`xelatex --version` and `kpsewhich STIXTwoMath-Regular.otf` before use.
On macOS this setup has not yet been execution-tested; the reference build was
performed on Linux.

## Generate a report

Run from the repository root (or invoke the script using its absolute path):

```bash
python3 tools/documentation/generate_report.py \
  tests/verification/VER-TRA/VER-TRA-001_Verification_Test_Case_Expanded.md
```

The PDF is saved next to the source as `VER-TRA-001_Verification_Report.pdf`.
The document ID and title are read from the leading Markdown H1, for example:

```markdown
# VER-TRA-001 — Free Translational Motion
```

No YAML header is required. `--document-id` and `--title` can override the title
fields. Optional metadata: `--issue T08`, `--revision 1.0`, `--status 'PASS'`,
`--project-label 'SDF Light'`. Supply a PASS label only when supported by reviewed
execution evidence. Existing source headings, equations and code blocks remain
in the source; presentation-only normalization happens in a temporary directory.

## Reference build and review

To reproduce a review copy of the approved VER-ROT-002 layout without touching
the published PDF:

```bash
python3 tools/documentation/generate_report.py \
  tests/verification/VER-ROT/VER-ROT-002_Verification_Test_Case_Expanded.md \
  --issue T08 --status 'Reported result: 72/72 tests passed' \
  --summary-new-page --output /tmp/VER-ROT-002-review.pdf
```

The generator performs three XeLaTeX passes for contents and page references,
reports overfull boxes and missing glyphs, and only writes the requested PDF
following a successful build. Use `--force` only to replace an existing PDF
intentionally. No source file or test result is modified. Use trusted SDF
Markdown only; shell escape is disabled. Layout warnings require manual review.

Review every report for formula rendering, long table cells, complete content,
working links, page breaks and the accuracy of reported test results. A generated
PDF does not imply review, approval or a passing test. Commit the Markdown and
approved PDF together when changing a specification.

## Design files

- `templates/sdf-verification.tex`: shared A4 layout, fonts, colors, header/footer,
  native mathematics, tables, code blocks and linked contents.
- `templates/sdf-inline-code.lua`: permits line wrapping at spaces in inline code.
- `../tools/documentation/generate_report.py`: portable command-line entry point.

Scientific Report templates and CI generation are outside this initial scope.
