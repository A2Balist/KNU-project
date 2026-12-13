# 라즈베리 파이에서:  make        -> mcu_bridge, rc_console
#                    sudo make install   -> /usr/local/bin 에 복사, 부팅 때 자동 실행 서비스 등록
# protocol.h는 ../rc_mega/protocol.h (Mega와 같은 파일)를 그대로 쓴다. mega_pi 폴더째로 복사할 것.

CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=gnu11
override CPPFLAGS += -I../rc_mega
LDLIBS  += -lm

all: mcu_bridge rc_console

mcu_bridge: mcu_bridge.c rc_link.c json_mini.c rc_link.h json_mini.h ../rc_mega/protocol.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ mcu_bridge.c rc_link.c json_mini.c $(LDLIBS)

rc_console: rc_console.c json_mini.c json_mini.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ rc_console.c json_mini.c $(LDLIBS)

install: all
	install -m 755 mcu_bridge rc_console /usr/local/bin/
	install -m 644 mcu_bridge.service /etc/systemd/system/
	systemctl daemon-reload
	systemctl enable --now mcu_bridge

clean:
	rm -f mcu_bridge rc_console

.PHONY: all install clean
