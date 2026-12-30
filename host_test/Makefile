# Host unit tests for xzg_radio_component (no IDF, no cJSON). `make test`.
C = ..
CFLAGS += -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -g -I$(C)/include -I$(C)/src -I. -DZB_HOST=1
SAN = -fsanitize=address,undefined
SRC = $(wildcard $(C)/src/*.c)
B = build
TESTS = test_radio test_radio_fw test_flash_ti test_flash_gecko test_flash_esp test_zboss test_scan test_nv_ieee test_backup
all: test
$(B):
	mkdir -p $(B)
# every radio test links the whole src/ (probes, detection, manifests, flash engines, codecs)
$(B)/test_%: test_%.c $(SRC) | $(B)
	$(CC) $(CFLAGS) $(SAN) -o $@ $^
test: $(addprefix $(B)/,$(TESTS))
	@set -e; for t in $(TESTS); do echo $(B)/$$t; $(B)/$$t; done
clean:
	rm -rf $(B)
.PHONY: all test clean
# bench tool against a real radio behind an XZG TCP bridge (not part of `make test`)
hwtool: $(B)/hwtool
$(B)/hwtool: hwtool.c $(SRC) | $(B)
	$(CC) $(CFLAGS) -o $@ $^
.PHONY: hwtool
