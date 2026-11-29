# =====================================================================================
#  Makefile del simulador de PC (Linux / macOS / Windows con MSYS2 o WSL)
#     make            -> compila ./rover_sim
#     make run        -> ejecuta todos los escenarios y deja los registros en resultados/
#     make test       -> pruebas unitarias de los modulos portables
# =====================================================================================
FW      = ../ROB3D
CC     ?= gcc
CFLAGS  = -std=c99 -O2 -Wall -Wextra -Wno-unused-parameter -DROVER_SIM -D_DEFAULT_SOURCE -I$(FW) -I.
LDLIBS  = -lm

PORTABLE = rover_linebuf.c rover_params.c rover_pid.c rover_odometry.c \
           rover_pose_controller.c rover_wheel_control.c rover_mission.c \
           rover_metrics.c rover_parsers.c rover_logger.c rover_comm_msgs.c \
           rover_control.c rover_supervisor.c rover_commands.c
SIMSRC   = sim_main.c sim_hw.c sim_port.c sim_comm.c sim_sensing.c

SRCS = $(addprefix $(FW)/,$(PORTABLE)) $(SIMSRC)

all: rover_sim

rover_sim: $(SRCS) $(wildcard $(FW)/*.h) sim_model.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LDLIBS)

unit_tests: unit_tests.c $(addprefix $(FW)/,$(PORTABLE)) sim_hw.c sim_port.c sim_comm.c sim_sensing.c
	$(CC) $(CFLAGS) -o $@ unit_tests.c $(addprefix $(FW)/,$(PORTABLE)) sim_hw.c sim_port.c sim_comm.c sim_sensing.c $(LDLIBS)

test: unit_tests
	./unit_tests

run: rover_sim
	mkdir -p resultados
	./rover_sim -s escenarios/comparar_goal.txt   -o resultados/comparar_goal.txt   -t
	./rover_sim -s escenarios/comparar_square.txt -o resultados/comparar_square.txt -t
	./rover_sim -s escenarios/pruebas_ruedas.txt  -o resultados/pruebas_ruedas.txt  -t

clean:
	rm -f rover_sim unit_tests

.PHONY: all run test clean
