REM pandoc -t beamer --pdf-engine="C:\Program Files\MiKTeX 2.9\miktex\bin\x64\lualatex.exe" -V theme:metropolis -V mainfont="Palatino" -V monofont="Inconsolata" -V mathfont="Asana Math" -V urlcolor=blue --template=template.latex kalman_tutorial.md -o kalman_tutorial.pdf
REM pandoc -t beamer --pdf-engine="C:\Program Files\MiKTeX 2.9\miktex\bin\x64\lualatex.exe" -V theme:metropolis -V mainfont="Palatino" -V monofont="Inconsolata" -V urlcolor=blue --template=template.latex kalman_tutorial.md -o kalman_tutorial.pdf
pandoc -t beamer --pdf-engine="C:\Program Files\MiKTeX 2.9\miktex\bin\x64\lualatex.exe" -V theme:cambridgeus -V colortheme:orchid -V mainfont="Palatino Linotype" -V monofont="Inconsolata" -V mathfont="XITS Math" -V urlcolor=blue --template=template.latex kalman_tutorial.md -o kalman_tutorial.pdf

REM d:\Users\Sumeer\Impressive-0.13.0-beta1-win32\Impressive.exe --fullscreen --page-progress --mousedelay 500 --tracking --transtime 0 --duration 35m kalman_tutorial.pdf | tee timestats`date +"__%d-%m__%H:%M"`.txt
REM

