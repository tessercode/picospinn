# Licences

PicoSpinn's software, hardware design and documents are open. Four licences cover the repository, one for each
kind of work; the notebooks may be shared and adapted but not sold. Copyright 2026 Lucas S. Hindman,
except the third-party material listed below.

| What | Where | Licence | Text |
|---|---|---|---|
| Software: the firmware, the shared core, the simulator, the board library, the tools, PicoSpinn Studio, the scripts that build the notebooks, and the experiment files (`*.json`) | `firmware/`, `nib/`, `tools/`, `studio/`, `notebook/tools/`, `.github/`, and every experiment file wherever it is | Apache License 2.0 | [`LICENSE`](LICENSE) |
| Hardware: the carrier board's schematic, layout, generators, fabrication files and bill of materials, and the KiCad library | `hardware/` | CERN Open Hardware Licence Version 2 - Permissive (CERN-OHL-P v2) | [`hardware/LICENSE`](hardware/LICENSE) |
| The notebooks: text, figures, page designs and the built PDFs, here or copied elsewhere in the repository (`studio/testdata/booklets/`) | `notebook/` (but for its scripts and experiment files) | Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0) | [`notebook/LICENSE`](notebook/LICENSE) |
| The documents: the specification, the design notes, the test log | `docs/`, `SPEC.md`, `README.md` and the other `*.md` files outside `notebook/`, and the citation data (`CITATION.cff`, `.zenodo.json`) | Creative Commons Attribution 4.0 International (CC BY 4.0) | [`docs/LICENSE`](docs/LICENSE) |

In short: use, change and pass on the software, the hardware design and the documents, in teaching, research or a
product, and keep the notices. For the documents, give credit: "PicoSpinn, Lucas S. Hindman" and a link to this
repository.

**The notebooks** may be copied, printed, taught from and adapted with the same credit, but **not for commercial
purposes** (selling printed copies, for one), and what you make from them must be shared under the same licence.
Printing them for a class or for yourself is fine. For anything commercial, ask the author. The experiment files
the notebooks describe are software, under Apache 2.0, and can be used in any way.

The published source carries each notebook as its built PDF (`notebook/book1/dist/` and so on) with its experiment
files; the pages' designs, the figures and the scripts that build the books are not published. The published
source is a part of the author's repository (the top-level `README.md` says what is in it), so a path this file
names that is not there (`studio/`, `logos/`, the other paths under `notebook/`) is in the author's repository
only.

Source files and the published documents say their licence in their first lines (`SPDX-License-Identifier`), so
that a file copied out of the repository still carries it. Files that cannot hold a comment, or that a tool
writes (experiment files, recorded results, fabrication files, the board files, images), do not: the table
above covers them by where they are.

## Not covered

- **The name and the logos.** "PicoSpinn" and "TesserCode", and the logos in `logos/`, `studio/app/src/brand/`,
  the application's icons and the board's silkscreen, are not licensed by the above. The Boise State University and
  ENDS Lab logos belong to their owners and are used here with their permission; that permission is this project's and
  does not pass to anyone else. A board or a program you
  change and pass on should not carry any of these logos, and should not be called PicoSpinn in a way that
  suggests it comes from this project.

## Third-party material in this repository

| What | Where | Licence |
|---|---|---|
| The Pico SDK's import script (Raspberry Pi (Trading) Ltd.) | `firmware/pico_sdk_import.cmake`, `nib/pico/pico_sdk_import.cmake` | BSD 3-Clause, in the file |
| A 5x7 font from Adafruit_GFX (Adafruit Industries) | `firmware/src/controller/oled_font.h` | BSD, in the file |
| The fonts Architects Daughter and Courier Prime, set into the notebooks' PDFs | `notebook/tools/fonts/` (with the notebooks' scripts: not in the published source) | SIL Open Font License 1.1 (its text is beside the fonts, and at <https://openfontlicense.org>) |
| Footprints and symbols copied into the board files from KiCad's libraries, and the JST pad geometry in `hardware/kicad/` | inside `hardware/carrier/carrier.kicad_pcb`, `carrier.kicad_sch` and `hardware/kicad/PicoSpinn.pretty` | CC BY-SA 4.0 with KiCad's exception, which lets a design that uses them be licensed as its owner likes |

The firmware links the Raspberry Pi Pico SDK (BSD 3-Clause) and Studio its Rust and JavaScript dependencies, each
under its own licence; none of them is kept in this repository.

## For a hardware design passed on (CERN-OHL-P v2, section 3)

    Copyright 2026 Lucas S. Hindman.
    This source describes Open Hardware and is licensed under the CERN-OHL-P v2.
    You may redistribute and modify this documentation and make products using it under the terms of the
    CERN-OHL-P v2 (https://cern.ch/cern-ohl). This documentation is distributed WITHOUT ANY EXPRESS OR IMPLIED
    WARRANTY, INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
    Please see the CERN-OHL-P v2 for applicable conditions.
    Source location: https://github.com/tessercode/picospinn
