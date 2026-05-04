---
title:    AoA3 timings
subtitle: 
author:   Sumeer Bhatara
date:     30, August 2021
fontsize: 10pt
output:
 beamer_presentation:
   theme: "Copenhagen" 
   # https://deic-web.uab.cat/~iblanes/beamer_gallery/index_by_theme.html
   #theme: "metropolis" # special
   colortheme: "dolphin"
   # https://deic-web.uab.cat/~iblanes/beamer_gallery/index_by_color.html
   fonttheme: "structurebold"
   # https://deic-web.uab.cat/~iblanes/beamer_gallery/index_by_font.html
   latex_engine: xelatex # for metropolis theme
   toc: true
   slide_level: 2
   keep_tex: true
   #includes:
   #   in_header: preamble.tex
classoption: "aspectratio=169"
header-includes:
  - \usepackage{tikz}
  - \usetikzlibrary{arrows.meta, arrows, shadows}
  - \usepackage{longtable,booktabs}
---

# Settings

- Azimuth is from $-65^\circ$ to $65^\circ$ and elevation is from $-15^\circ$ to $15^\circ$

- Azimuth angle is quantized to $0.1^\circ$

- Amat is generated at init and reused throughout across all frames

- Maximum of 3 azimuths are selected per detection and 2 elevations per azimuth

- 512 detections are assumed per frame

# Timing report
\fontsize{9pt}{11}\selectfont

| **Function**                        | **$0.1^\circ$ elevation** | **$0.5^\circ$ elevation** |
|-------------------------------------|--------------------------:|--------------------------:|
| Capon spectral estimation           | 14.0                      |  13.70                    |
| Spectral peak picking (azimuth)     |  0.6                      |   0.60                    |
| Dictionary creation time            | 14.0                      |   2.30                    |
| Matrix multiplication $A^H b$       | 13.0                      |   2.70                    |
| Peak finding (1st elevation)        |  0.2                      |   0.03                    |
| Create $A_{\mathrm{supp}}$          |  0.5                      |   0.50                    |
| Compute $A_{\mathrm{supp}}^T 
    A_{\mathrm{supp}}$ and 
    $A_{\mathrm{supp}}^T B$           |  1.3                      |   1.30                    |
| Compute $b = b - 
      A_{\mathrm{supp}}^+b$           |  0.22                     |   0.22                    |
| Compute $A^H b$                     | 12.9                      |   2.64                    |
| Peak finding (2nd elevation)        |  0.2                      |   0.04                    |
| Compute norm and filter based on eps|  0.1                      |   0.10                    |
| **Total**                           | **57.0**                  |  **24.13**                |                 





