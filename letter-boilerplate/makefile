TEX = pandoc
src = template.tex letter.md
FLAGS = --pdf-engine="C:\Program Files\Miktex 2.9\miktex\bin\x64\xelatex.exe"

output.pdf : $(src)
	$(TEX) $(filter-out $<,$^ ) -o $@ --template=$< $(FLAGS)

.PHONY: clean
clean :
	rm output.pdf
