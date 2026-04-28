CC := gcc
CFLAGS := -std=c11 -Wall -Wextra -DUNIT_TEST -I..\include
LDFLAGS := -lm

SOURCES := unit_pid_mpu6050.c unit_pid_pwm.c test_pid_mpu6050.c test_pid_pwm.c test_runner.c
TARGET := run_tests

all: $(TARGET)

$(TARGET): $(SOURCES)
	$(CC) $(CFLAGS) -o $(TARGET) $(SOURCES) $(LDFLAGS)

clean:
	rm -f $(TARGET) *.o

.PHONY: all clean
