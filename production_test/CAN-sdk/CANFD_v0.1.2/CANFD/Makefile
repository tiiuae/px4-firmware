all:
	@if [ -e src/Makefile ]; then	\
	cd src && make;		\
	fi
	cd examples && make

clean:
	rm -f *.o *~ *.tmp \#* .\#*
	@if [ -e src/Makefile ]; then \
	cd src && make clean;		\
	fi
	cd examples && make clean

release:
	rm -rf src
