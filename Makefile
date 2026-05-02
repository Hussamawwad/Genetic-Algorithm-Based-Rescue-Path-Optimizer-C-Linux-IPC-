CC = gcc
CFLAGS = -Wall -Wextra -O2 -std=c11
LDFLAGS = -lm

TARGET = rescue_robot
OBJS = main.o config.o environment.o astar.o genetic.o ipc_worker.o

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $(TARGET) $(OBJS) $(LDFLAGS)

main.o: main.c config.h environment.h astar.h genetic.h ipc_worker.h
	$(CC) $(CFLAGS) -c main.c

config.o: config.c config.h
	$(CC) $(CFLAGS) -c config.c

environment.o: environment.c environment.h
	$(CC) $(CFLAGS) -c environment.c

astar.o: astar.c astar.h environment.h
	$(CC) $(CFLAGS) -c astar.c

genetic.o: genetic.c genetic.h environment.h config.h
	$(CC) $(CFLAGS) -c genetic.c

ipc_worker.o: ipc_worker.c ipc_worker.h genetic.h environment.h config.h
	$(CC) $(CFLAGS) -c ipc_worker.c

clean:
	rm -f $(OBJS) $(TARGET)

run: $(TARGET)
	./$(TARGET) config.txt

.PHONY: all clean run
