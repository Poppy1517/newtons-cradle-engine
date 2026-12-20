ENGINE_DIR := engine/newton_cradle

.PHONY: all run test clean

all:
	$(MAKE) -C $(ENGINE_DIR) all

run:
	$(MAKE) -C $(ENGINE_DIR) run

test:
	$(MAKE) -C $(ENGINE_DIR) test

clean:
	$(MAKE) -C $(ENGINE_DIR) clean
