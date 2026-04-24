CC		= gcc
CFLAGS	= -O3 -I include #-g for dbg
RM		= rm -f

SRC		= src

COMMON	=	$(SRC)/satellite.c \
			$(SRC)/dcm_definitions.c \
			$(SRC)/scenerio.c \
			$(SRC)/vector_math.c \
			$(SRC)/attitude_dynamics_ctrl.c \
			$(SRC)/integrator.c


all: test #tool

test: $(SRC)/test.c $(COMMON)
	$(CC) $(CFLAGS) $(COMMON) $(SRC)/test.c -o test -lm

#tool: 


clean:
	$(RM) test
